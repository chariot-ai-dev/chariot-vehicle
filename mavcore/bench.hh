// bench.hh (tests only): the connector as it runs (Terminator, Connector, Transport on a pseudo-terminal whose
// write() the test controls), fed with frames at exact times. Times are absolute ms; every case starts fresh
// with up() at 1000.
#pragma once
#include <pty.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "mavcore/connector.hh"
#include "mavcore/terminator.hh"
#include "test/check.hh"

using namespace mavcore;

// one decoded frame as the autopilot would take it
struct Got { uint32_t id; uint16_t cmd = 0; float p1 = 0, p2 = 0, vx = 0, w = 0; int sys = 0, comp = 0; uint64_t ms = 0; uint32_t date = 0; };

// the terminator's view of the channel; time may pass while it asks
struct Via : Channel {
    Channel& c; std::function<void()> asked;
    explicit Via(Channel& x) : c(x) {}
    uint64_t now() override { return c.now(); }
    bool current() override { return c.current(); }
    bool unread() override { const bool u = c.unread(); if (asked) asked(); return u; }
    Put  put(const uint8_t* d, size_t n) override { return c.put(d, n); }
    Put  resume() override { return c.resume(); }
    void spoil() override { c.spoil(); }
};

struct Bench {
    int m = -1, sl = -1;
    uint64_t now = 1000;
    // the kernel's side of the channel
    bool blocked = false; int fail = 0;          // EAGAIN / this errno on every write
    std::function<void()> on_write;              // just before the kernel takes something
    std::function<void(const Event&)> on_event;  // inside the terminator's callback
    std::function<void()> on_clock;              // whenever the clock is read: the time may jump right before it
    std::function<void()> on_try;                // before every attempt, also one that takes nothing
    int intr = 0;                                // so many attempts are interrupted (EINTR)
    long piece = -1;                             // the next write takes this many bytes (once), or, with `every`, each one
    bool every = false;
    long short_left = -1;                        // take this many bytes in all, then EAGAIN (-1: no limit)
    std::vector<Got> got; mav::Parser rx;        // what arrived at the autopilot, in order
    std::vector<uint8_t> raw;
    std::vector<Event> evs;
    Connector c{[this] { if (on_clock) on_clock(); return now; }};
    Via via{c.channel()};
    Terminator t;
    uint8_t seq = 0;

    explicit Bench(Config cfg = {}) : t(cfg, via, [this](const Event& e) { evs.push_back(e); if (on_event) on_event(e); }) {
        reopen();
    }
    ~Bench() { c.transport.close(); if (m >= 0) ::close(m); if (sl >= 0) ::close(sl); }
    void reopen() {
        if (m >= 0) { ::close(m); ::close(sl); }
        char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
        rx = mav::Parser();                      // the autopilot's port starts clean, too (one that does not: Plain in stop_test.cc)
        c.transport.set_io_for_test(nullptr, [this](int, void* b, size_t n) -> long {
            if (on_try) on_try();
            if (intr > 0) { --intr; errno = EINTR; return -1; }
            if (fail) { errno = fail; return -1; }
            if (blocked || short_left == 0) { errno = EAGAIN; return -1; }
            if (on_write) on_write();
            size_t k = short_left > 0 ? std::min<size_t>(n, size_t(short_left)) : n;
            if (piece > 0) { k = std::min(k, size_t(piece)); if (!every) piece = -1; }
            if (short_left > 0) short_left -= long(k);
            const uint8_t* p = static_cast<const uint8_t*>(b);
            raw.insert(raw.end(), p, p + k);
            rx.feed(p, k, [this](const mav::Frame& f) {
                Got g{f.msgid}; g.ms = now;
                if (f.msgid == mav::CommandLong::ID) {
                    const auto x = mav::CommandLong::unpack(f.payload);
                    g.cmd = x.command; g.p1 = x.param1; g.p2 = x.param2; g.sys = x.target_system; g.comp = x.target_component;
                } else if (f.msgid == mav::SetPositionTargetLocalNed::ID) {
                    const auto x = mav::SetPositionTargetLocalNed::unpack(f.payload);
                    g.vx = x.vx; g.w = x.yaw_rate; g.date = x.time_boot_ms; g.sys = x.target_system; g.comp = x.target_component;
                }
                got.push_back(g);
            });
            return long(k);
        });
        std::string e; CHECK(c.transport.open(std::string("serial:") + name, &e));
    }

    // --- frames from the autopilot, 1/1; they reach the terminator at `now`
    std::vector<uint8_t> batch; bool batching = false;
    template <class M> void rxm(const M& msg) {
        uint8_t b[mav::kMaxFrame]; const size_t k = mav::encode_msg(1, 1, seq++, msg, b);
        batch.insert(batch.end(), b, b + k);
        if (!batching) deliver();
    }
    void deposit() { c.received(c.transport.connection(), now, batch.data(), batch.size()); batch.clear(); }
    void arrives(const std::function<void()>& f) { batching = true; f(); batching = false; deposit(); }     // read, not yet handled
    void deliver() { deposit(); c.service(t, false); }
    void hb(uint32_t mode, bool armed, uint8_t status = 4) {
        mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = mode; h.system_status = status;
        h.base_mode = uint8_t(1 | (armed ? 0x80 : 0)); h.mavlink_version = 3; rxm(h);
    }
    void rc(uint16_t thr = 1500, uint16_t steer = 1500) {
        mav::RcChannels r; r.chancount = 8; r.chan1_raw = steer; r.chan2_raw = 1500; r.chan3_raw = thr; r.chan4_raw = 1500; rxm(r);
    }
    void ekf(uint16_t flags = 0x33F) { mav::EkfStatusReport k; k.flags = flags; rxm(k); }
    bool dates = true;                           // good() brings an ATTITUDE, too, which dates the setpoints
    long lead = 0;                               // the controller's clock is this much behind ours
    uint32_t ctl() const { return uint32_t(long(now) - lead); }
    void att() { att(ctl()); }
    void att(uint32_t boot, float yaw = 0) { mav::Attitude a; a.time_boot_ms = boot; a.yaw = yaw; rxm(a); }
    void pos() { pos(ctl()); }
    void pos(uint32_t boot, float north = 1) { mav::LocalPositionNed p; p.time_boot_ms = boot; p.x = north; rxm(p); }
    void ack(uint16_t cmd, uint8_t result = 0, uint8_t sys = 1, uint8_t comp = 191) {
        mav::CommandAck a; a.command = cmd; a.result = result; a.target_system = sys; a.target_component = comp; rxm(a);
    }
    void good(uint32_t mode, bool armed = true) { hb(mode, armed); rc(); ekf(); if (dates) att(); }
    void tick() { c.service(t, true); }
    void at(uint64_t ms) { now = ms; }
    CmdRefuse cmd(float v, uint32_t s) { return t.set_cmd(TwistCmd{v, 0, now, s}, now); }
    CmdRefuse steer(float v, float angle, uint32_t path = 0) { return t.set_cmd(SteerCmd{v, angle, path, now, 1}, now); }
    int reason(Ev k) const { int v = -1; for (auto& e : evs) if (e.kind == k) v = e.value; return v; }      // the last one's

    void up(bool armed = true) { at(1000); hb(HOLD, armed); rc(); ekf(); att(); pos(); tick(); CHECK(t.link() == Link::UP); }
    void engaging() { up(); at(1010); CHECK(t.engage(now) == Refuse::OK); tick(); CHECK(t.drive() == Drive::ENGAGING); }
    void active() {
        up(); CHECK(t.engage(now) == Refuse::OK); tick(); ack(176); hb(GUIDED, true); tick(); CHECK(t.drive() == Drive::ACTIVE);
        at(1020); cmd(0.5f, 1); at(1050);                            // the zero of 1000, then every 50 ms
        for (int i = 0; i < 9; ++i) { ack(511); tick(); }           // one after the other
        CHECK_NEAR(check::last(sps()).vx, 0.05, 1e-5);
        got.clear();
    }
    std::vector<Got> sps() const { std::vector<Got> o; for (auto& g : got) if (g.id == mav::SetPositionTargetLocalNed::ID) o.push_back(g); return o; }
    int moving(size_t from = 0) const { int k = 0; auto s = sps(); for (size_t i = from; i < s.size(); ++i) k += s[i].vx != 0 || s[i].w != 0; return k; }
    int cmds(uint16_t id, float p2 = -1) const { int k = 0; for (auto& g : got) k += g.cmd == id && (p2 < 0 || g.p2 == p2); return k; }
    int count(Ev k) const { int n = 0; for (auto& e : evs) n += e.kind == k; return n; }
    // the channel takes nothing; telemetry and commands keep coming until `end`
    void drive_blocked(uint64_t end) {
        for (uint64_t s = now + 10; s <= end; s += 10) {
            at(s); if (s == 1100) blocked = true;
            if (s % 50 == 0) { good(GUIDED); cmd(0.5f, uint32_t(s)); }
            tick();
        }
        CHECK(t.drive() == Drive::ACTIVE);
    }
};

inline bool is_hold(const Got& g) { return g.cmd == 176 && g.p1 == 1 && g.p2 == float(HOLD); }
inline bool is_disarm(const Got& g, bool forced) { return g.cmd == 400 && g.p1 == 0 && g.p2 == (forced ? 21196.0f : 0.0f); }
