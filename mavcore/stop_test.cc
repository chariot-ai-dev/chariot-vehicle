// stop_test: who has the chair, and what still leaves the connector after a stop. The connector as it runs
// (Terminator, Connector, Transport on a pseudo-terminal whose write() the test controls), fed with frames
// at exact times. Times are absolute ms; every case starts fresh with up() at 1000.
#include <pty.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <string>
#include <vector>

#include "mavcore/connector.hh"
#include "mavcore/terminator.hh"
#include "test/check.hh"

using namespace mavcore;

namespace {

// one decoded frame as the autopilot would take it
struct Got { uint32_t id; uint16_t cmd = 0; float p1 = 0, p2 = 0, vx = 0, w = 0; int sys = 0, comp = 0; uint64_t ms = 0; };

struct Bench {
    int m = -1, sl = -1;
    uint64_t now = 1000;
    // the kernel's side of the channel
    bool blocked = false; int fail = 0;          // EAGAIN / this errno on every write
    long short_left = -1;                        // take this many bytes in all, then EAGAIN (-1: no limit)
    std::vector<Got> got; mav::Parser rx;        // what arrived at the autopilot, in order
    std::vector<uint8_t> raw;
    std::vector<Event> evs;
    Connector c;
    Terminator t;
    uint8_t seq = 0;

    explicit Bench(Config cfg = {}) : t(cfg, c.out(), [this](const Event& e) { evs.push_back(e); }) {
        reopen();
    }
    ~Bench() { c.transport.close(); if (m >= 0) ::close(m); if (sl >= 0) ::close(sl); }
    void reopen() {
        if (m >= 0) { ::close(m); ::close(sl); }
        char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
        rx = mav::Parser();                      // the autopilot's port starts clean, too
        c.transport.set_io_for_test(nullptr, [this](int, void* b, size_t n) -> long {
            if (fail) { errno = fail; return -1; }
            if (blocked || short_left == 0) { errno = EAGAIN; return -1; }
            const size_t k = short_left > 0 ? std::min<size_t>(n, size_t(short_left)) : n;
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
                    g.vx = x.vx; g.w = x.yaw_rate; g.sys = x.target_system; g.comp = x.target_component;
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
    void deliver() { deposit(); c.service(t, now, false); }
    void hb(uint32_t mode, bool armed, uint8_t status = 4) {
        mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = mode; h.system_status = status;
        h.base_mode = uint8_t(1 | (armed ? 0x80 : 0)); h.mavlink_version = 3; rxm(h);
    }
    void rc(uint16_t thr = 1500, uint16_t steer = 1500) {
        mav::RcChannels r; r.chancount = 8; r.chan1_raw = steer; r.chan2_raw = 1500; r.chan3_raw = thr; r.chan4_raw = 1500; rxm(r);
    }
    void ekf(uint16_t flags = 0x33F) { mav::EkfStatusReport k; k.flags = flags; rxm(k); }
    void att() { mav::Attitude a; a.time_boot_ms = uint32_t(now); rxm(a); }
    void pos() { mav::LocalPositionNed p; p.time_boot_ms = uint32_t(now); p.x = 1; rxm(p); }
    void ack(uint16_t cmd, uint8_t result = 0) { mav::CommandAck a; a.command = cmd; a.result = result; rxm(a); }
    void good(uint32_t mode, bool armed = true) { hb(mode, armed); rc(); ekf(); }
    void tick() { c.service(t, now, true); }
    void at(uint64_t ms) { now = ms; }
    void cmd(float v, uint32_t s) { t.set_cmd(v, 0, s, now); }

    void up(bool armed = true) { at(1000); hb(HOLD, armed); rc(); ekf(); att(); pos(); tick(); CHECK(t.link() == Link::UP); }
    void engaging() { up(); at(1010); CHECK(t.engage(now) == Refuse::OK); tick(); CHECK(t.drive() == Drive::ENGAGING); }
    void active() {
        engaging(); at(1020); ack(176); hb(GUIDED, true); tick(); CHECK(t.drive() == Drive::ACTIVE);
        cmd(0.5f, 1); at(1050);
        for (int i = 0; i < 9; ++i) ack(511);
        tick();
        CHECK_NEAR(sps().back().vx, 0.05, 1e-5);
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

bool is_hold(const Got& g) { return g.cmd == 176 && g.p1 == 1 && g.p2 == float(HOLD); }
bool is_disarm(const Got& g, bool forced) { return g.cmd == 400 && g.p1 == 0 && g.p2 == (forced ? 21196.0f : 0.0f); }

}  // namespace

// ---- 1. a stop beats old motion -----------------------------------------------------------------------

TEST(estop_after_a_blocked_channel_is_the_first_thing_that_leaves) {
    for (uint64_t last : {uint64_t(1350), uint64_t(2600), uint64_t(6000)}) {
        Bench b; b.active(); b.drive_blocked(last);
        b.at(last + 50); b.t.estop(b.now); b.tick();
        b.blocked = false; b.c.transport.flush(b.now);
        CHECK(b.got.size() >= 3);
        if (b.got.size() < 3) continue;
        CHECK(is_disarm(b.got[0], true)); CHECK(is_hold(b.got[1]));
        CHECK_EQ(b.moving(), 0); CHECK(!b.sps().empty());          // the zero follows, nothing that moves
        for (auto& g : b.got) if (g.cmd) { CHECK_EQ(g.sys, 1); CHECK_EQ(g.comp, 1); }
        CHECK_EQ(b.c.transport.drops(), uint64_t(0));
    }
}

TEST(every_end_of_driving_drops_the_motion_that_has_not_left) {
    const std::vector<std::pair<const char*, void (*)(Bench&)>> ends = {
        {"disengage", [](Bench& b) { b.t.disengage(b.now); }},
        {"disarm", [](Bench& b) { b.t.disarm(b.now); }},
        {"set_mode HOLD", [](Bench& b) { b.t.set_mode(HOLD, b.now); }},
        {"sticks", [](Bench& b) { b.rc(1800); }},
        {"mode", [](Bench& b) { b.hb(MANUAL, true); }},
        {"disarmed", [](Bench& b) { b.hb(GUIDED, false); }},
        {"commands stop", [](Bench& b) { for (int i = 0; i < 40; ++i) { b.at(b.now + 10); if (i % 5 == 0) b.good(GUIDED); b.tick(); } }},
        {"link stale", [](Bench& b) { for (int i = 0; i < 160; ++i) { b.at(b.now + 10); if (i % 5 == 0) b.cmd(0.5f, uint32_t(b.now)); b.tick(); } }},
    };
    for (auto& [name, end] : ends) {
        Bench b; b.active(); b.drive_blocked(2600);
        b.at(2650); end(b); b.tick();
        CHECK(b.t.drive() != Drive::ACTIVE);
        b.blocked = false; b.c.transport.flush(b.now);
        for (int i = 0; i < 30; ++i) { b.at(b.now + 10); b.tick(); }
        if (b.moving() != 0) std::printf("  after '%s': %d moving setpoints\n", name, b.moving());
        CHECK_EQ(b.moving(), 0);
        const std::string n = name;
        if (n != "mode" && n != "disarmed") {                      // the operator's mode is left alone
            CHECK(b.cmds(176, float(HOLD)) >= 1);
            size_t hold = 0, sp = b.got.size();
            for (size_t i = b.got.size(); i-- > 0;) { if (is_hold(b.got[i])) hold = i; if (b.got[i].id == 84) sp = i; }
            CHECK(hold < sp);
        }
        if (n == "disarm") CHECK(is_disarm(b.got[0], false) || is_hold(b.got[0]));
    }
}

TEST(a_channel_that_opens_again_gets_one_current_setpoint) {
    Bench b; b.active(); b.drive_blocked(2600);
    b.at(2610); b.tick();
    b.blocked = false; b.c.transport.flush(b.now);
    CHECK(b.sps().size() <= 1);                                    // not the 31 of the last 1.5 s
}

TEST(a_setpoint_expires_in_the_queue) {
    for (uint64_t late : {uint64_t(1605), uint64_t(1900)}) {       // the control thread hung: nobody renewed or withdrew it
        Bench b; b.active(); b.drive_blocked(1500);
        b.blocked = false; b.c.transport.flush(late);
        CHECK_EQ(b.sps().size(), size_t(0));
    }
}

TEST(a_half_sent_setpoint_is_not_valid_after_a_stop) {
    for (long cut : {1L, 10L, 40L, 64L}) {
        Bench b; b.active();
        b.at(1100); b.short_left = cut; b.good(GUIDED); b.cmd(0.5f, 2); b.tick();       // `cut` bytes of it leave
        b.at(1150); b.t.estop(b.now); b.tick();
        b.short_left = -1; b.c.transport.flush(b.now);
        CHECK_EQ(b.moving(), 0);
        CHECK(!b.got.empty() && is_disarm(b.got[0], true));        // and the frames after it are whole
        CHECK_EQ(b.cmds(176, float(HOLD)), 1);
        Bench d; d.active();
        d.at(1100); d.short_left = cut; d.good(GUIDED); d.cmd(0.5f, 2); d.tick();
        d.at(1110); d.t.disengage(d.now); d.short_left = -1; d.tick();
        CHECK_EQ(d.moving(), 0); CHECK_EQ(d.cmds(176, float(HOLD)), 1);
    }
}

TEST(a_setpoint_never_outlives_its_command) {
    Bench b; b.active();                                           // the command is of 1020
    for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); b.blocked = s >= 1250; if (s % 50 == 0) b.good(GUIDED); b.tick(); }
    const size_t n = b.sps().size();
    b.blocked = false; b.c.transport.flush(1325);                  // 25 ms old, its command 305 ms
    CHECK_EQ(b.sps().size(), n);
}

TEST(short_writes_and_a_blocked_queue_keep_frames_whole) {
    Bench b; b.active();
    for (uint64_t s = 1060; s <= 3000; s += 10) {
        b.at(s); b.short_left = (s / 10) % 7 ? 9 : 0;              // 9 bytes at most per tick: slower than we produce
        if (s % 50 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); }
        b.tick();
    }
    b.t.estop(b.now); b.tick(); b.short_left = -1;
    const size_t n = b.got.size(); b.c.transport.flush(b.now);
    CHECK(b.got.size() > n && is_disarm(b.got[n], true));
    CHECK(b.sps().size() > 0);
    CHECK_EQ(b.rx.stats().seq_gaps, b.c.transport.withdrawn());    // what did not arrive whole is what we withdrew
}

TEST(a_stop_waits_for_the_channel_and_is_not_used_up) {
    Bench b; b.active(); b.drive_blocked(1500);
    b.at(1510); b.t.disengage(b.now);
    for (; b.now < 5000; b.now += 10) { if (b.now % 50 == 0) b.good(GUIDED); b.tick(); }
    CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 0);                         // it never left: no answer is overdue
    b.blocked = false; b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(176), 1); CHECK_EQ(b.moving(), 0);
}

TEST(a_superseded_request_never_leaves) {
    Bench b; b.up(); b.blocked = true;
    b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK); b.tick();
    b.at(1020); b.t.disengage(b.now); b.tick();
    b.blocked = false; b.got.clear(); b.c.transport.flush(b.now);
    CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
    Bench d; d.up(false); d.blocked = true;
    d.at(1010); CHECK(d.t.arm(d.now) == Refuse::OK); d.tick();
    d.at(1020); d.t.disarm(d.now); d.tick();
    d.blocked = false; d.got.clear(); d.c.transport.flush(d.now);
    int arms = 0, disarms = 0; for (auto& g : d.got) { arms += g.cmd == 400 && g.p1 > 0.5f; disarms += is_disarm(g, false); }
    CHECK_EQ(arms, 0); CHECK_EQ(disarms, 1);
}

// ---- 2. a new connection inherits nothing -------------------------------------------------------------

TEST(a_reopened_channel_does_not_drive_on) {
    Bench b; b.active();
    b.at(1100); b.fail = EIO; b.good(GUIDED); b.tick();
    CHECK(!b.c.transport.is_open());
    b.fail = 0; b.got.clear(); b.reopen();
    b.at(1150); b.tick(); b.at(1200); b.cmd(0.5f, 3); b.tick();
    CHECK_EQ(b.sps().size(), size_t(0)); CHECK(b.t.drive() == Drive::IDLE); CHECK(b.t.link() == Link::DOWN);
    // the autopilot is still in GUIDED: HOLD, and driving needs a new engage
    b.at(1250); b.good(GUIDED); b.att(); b.pos(); b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK(b.t.engage(b.now) != Refuse::OK);
    b.at(1300); b.good(HOLD); b.cmd(0.5f, 4); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0);
    CHECK(b.t.engage(b.now) == Refuse::OK);
}

TEST(a_connection_replaced_within_one_tick_is_noticed) {
    Bench b; b.active(); b.got.clear();
    b.reopen();                                                    // closed and opened between two ticks: nobody saw it closed
    b.at(1100); b.cmd(0.5f, 2); b.tick();
    CHECK_EQ(b.sps().size(), size_t(0)); CHECK(b.t.drive() == Drive::IDLE);
}

TEST(bytes_requests_and_samples_of_the_old_connection_are_gone) {
    Bench b; b.up();
    {   // half a frame and a whole one of the old connection are still unread
        uint8_t f[mav::kMaxFrame]; mav::Statustext s; for (size_t i = 0; i < 50; ++i) s.text[i] = 'x';
        mav::encode_msg(1, 1, 0, s, f); b.batch.assign(f, f + 10); b.batching = true; b.deposit(); b.batching = false; }
    b.at(1010); CHECK(b.t.disarm(b.now) == Refuse::OK);            // unanswered when the channel goes
    b.tick(); const uint64_t old = b.c.transport.connection();
    b.batching = true; b.hb(HOLD, true); b.c.received(old, b.now, b.batch.data(), b.batch.size()); b.batch.clear(); b.batching = false;
    b.got.clear(); b.reopen();
    b.at(1100); b.tick(); CHECK(b.t.link() == Link::DOWN);         // the old heartbeat does not count
    b.at(1110); b.hb(HOLD, true);                                  // read at once: no residue in the parser
    CHECK(b.t.link() != Link::DOWN);
    b.at(1120); b.att(); b.tick(); CHECK(b.t.link() == Link::UP);
    CHECK(b.t.engage(b.now) == Refuse::STALE_DATA);                // RC and EKF were the old connection's
    b.ekf(); CHECK(b.t.engage(b.now) == Refuse::STALE_DATA);
    b.rc(); CHECK(b.t.engage(b.now) == Refuse::OK);
    CHECK_EQ(b.cmds(400), 0);
}

TEST(reports_heard_while_the_link_was_down_do_not_count) {
    Bench b; b.up();
    b.at(6100); b.tick(); CHECK(b.t.link() == Link::DOWN);
    b.at(6200); b.rc(); b.ekf(); b.at(6300); b.hb(HOLD, true); b.at(6301); b.att(); b.at(6310); b.tick();
    CHECK(b.t.link() == Link::UP);
    CHECK(b.t.engage(b.now) == Refuse::STALE_DATA);
}

TEST(an_unconfirmed_estop_goes_out_on_the_new_connection) {
    Bench b; b.active(); b.at(1100); b.blocked = true; b.t.estop(b.now); b.tick();
    b.fail = EIO; b.at(1110); b.tick(); b.fail = 0; b.blocked = false; b.got.clear(); b.reopen();
    b.at(1120); b.hb(GUIDED, true); b.tick();
    CHECK(b.got.size() >= 2 && b.cmds(400, 21196.0f) == 1 && b.cmds(176, float(HOLD)) == 1);
    CHECK(b.t.drive() == Drive::ESTOP);
}

TEST(a_hold_that_was_not_answered_is_asked_again_on_the_new_connection) {
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick();
    b.at(1070); b.fail = EIO; b.t.disarm(b.now); b.tick(); b.fail = 0; b.reopen(); b.got.clear();
    b.at(1100); b.tick(); b.hb(GUIDED, true); b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(400), 0);
}

// ---- 3. disarm, takeover, handshake ---------------------------------------------------------------------

TEST(disarm_ends_driving_at_once) {
    for (int result : {0, 4, -1}) {                                // accepted, denied, unanswered
        Bench b; b.active();
        b.at(1060); CHECK(b.t.disarm(b.now) == Refuse::OK); b.tick();
        CHECK(b.t.drive() == Drive::IDLE);
        b.at(1070); if (result >= 0) b.ack(400, uint8_t(result));
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK_EQ(b.moving(), 0); CHECK(!b.sps().empty());
        CHECK_EQ(b.cmds(400, 0), 1); CHECK(b.cmds(176, float(HOLD)) >= 1);      // a refused disarm does not leave it in GUIDED
        CHECK(b.t.engage(b.now) != Refuse::OK);
    }
}

TEST(disarm_during_the_handshake_cancels_it) {
    Bench b; b.engaging();
    b.at(1020); b.ack(176); b.at(1030); b.t.disarm(b.now); b.tick();
    b.at(1040); b.hb(GUIDED, true); b.at(1050); b.tick(); b.at(1060); b.cmd(0.5f, 2); b.at(1100); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.count(Ev::ENGAGED), 0);
}

TEST(engage_after_disarm_needs_a_heartbeat_that_shows_armed) {
    Bench b; b.up(); b.at(1010); b.t.disarm(b.now); b.tick();
    CHECK(b.t.engage(b.now) == Refuse::NOT_ARMED);
    b.at(1020); b.ack(400); CHECK(b.t.engage(b.now) == Refuse::NOT_ARMED);
    b.at(1100); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::OK);       // it did stay armed
}

TEST(engage_after_our_own_mode_change_needs_a_heartbeat_that_shows_hold) {
    Bench b; b.up(); b.at(1010); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::OK); b.tick(); b.at(1020); b.ack(176);
    CHECK(b.t.engage(b.now) == Refuse::MODE);                      // the last heartbeat still said HOLD
    b.at(1100); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::OK);
}

TEST(conditions_are_checked_again_when_a_request_leaves) {
    {   Bench b; b.up(false); b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK);
        b.at(1011); b.rc(1800); b.at(1012); b.hb(MANUAL, false); b.at(1020); b.tick(); b.at(1600); b.tick();
        int arms = 0; for (auto& g : b.got) arms += g.cmd == 400; CHECK_EQ(arms, 0); }
    {   Bench b; b.up(false); b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK);
        b.at(1011); b.rc(1800); b.at(1020); b.tick(); CHECK_EQ(b.cmds(400), 0); }
    {   Bench b; b.up(); b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK);
        b.at(1011); b.hb(MANUAL, false); b.at(1020); b.tick();
        CHECK_EQ(b.cmds(176, float(GUIDED)), 0); CHECK(b.t.drive() == Drive::YIELDED); }
    {   Bench b; b.up(); b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK);
        b.at(1011); b.ekf(0x1); b.at(1020); b.tick();
        CHECK_EQ(b.cmds(176, float(GUIDED)), 0); CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1); }
    {   Bench b; b.up(false); b.blocked = true;                    // the same while it waits for the channel
        b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK); b.tick(); b.at(1020); b.rc(1800); b.tick();
        b.blocked = false; b.at(1030); b.tick(); CHECK_EQ(b.cmds(400), 0); }
    {   Bench b; b.up(false); b.blocked = true;                    // and an old one does not leave late
        b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK); b.tick();
        for (; b.now < 2010; b.now += 10) { if (b.now % 50 == 0) b.good(HOLD, false); b.tick(); }
        b.blocked = false; b.tick(); CHECK_EQ(b.cmds(400), 0); CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 1);
        for (auto& e : b.evs) if (e.kind == Ev::ACK_TIMEOUT) CHECK_EQ(e.value, int(Refuse::BUSY)); }   // "not sent", not "unanswered"
}

TEST(conditions_are_checked_again_at_activation) {
    Bench b; b.engaging();
    b.at(1020); b.ack(176); b.ekf(0x1); b.hb(GUIDED, true); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::ENGAGED), 0); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1);
    CHECK_EQ(b.cmds(176, float(HOLD)), 1);                         // it is in GUIDED because of us
}

TEST(a_takeover_counts_even_if_it_is_over_in_the_same_batch) {
    {   Bench b; b.active(); b.at(1090); b.batching = true; b.rc(1800); b.rc(1500); b.batching = false; b.deposit();
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_STICKS), 1); CHECK_EQ(b.moving(), 0); }
    {   Bench b; b.active(); b.at(1090); b.batching = true; b.hb(MANUAL, true); b.hb(GUIDED, true); b.batching = false; b.deposit();
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_MODE), 1); CHECK_EQ(b.moving(), 0); }
    {   Bench b; b.active(); b.at(1090); b.batching = true; b.hb(GUIDED, false); b.hb(GUIDED, true); b.batching = false; b.deposit();
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_DISARMED), 1); CHECK_EQ(b.moving(), 0); }
}

TEST(a_takeover_during_the_handshake_ends_it) {
    {   Bench b; b.engaging(); b.at(1015); b.hb(MANUAL, true); b.at(1020); b.tick();
        b.at(1030); b.ack(176); b.at(2000); b.good(GUIDED); b.cmd(0.5f, 2); b.tick(); b.at(2050); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_MODE), 1); CHECK_EQ(b.moving(), 0);
        CHECK_EQ(b.cmds(176, float(HOLD)), 1); }                   // GUIDED came through after all: it was ours, it ends
    {   Bench b; b.engaging(); b.at(1015); b.rc(1800); b.rc(1500); b.tick(); b.at(1020); b.ack(176); b.hb(GUIDED, true); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::ENGAGED), 0); }
    {   Bench b; b.engaging(); b.at(1015); b.batching = true; b.ack(176); b.hb(GUIDED, true); b.hb(HOLD, true); b.hb(GUIDED, true);
        b.batching = false; b.deposit(); b.at(1020); b.tick();      // GUIDED, left again, GUIDED: not one unbroken grant
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::ENGAGED), 0); }
}

TEST(only_release_ends_a_yield) {
    Bench b; b.active(); b.at(1060); b.rc(1800); b.tick(); CHECK(b.t.drive() == Drive::YIELDED);
    b.at(1070); b.rc(); b.hb(HOLD, true);
    b.t.disengage(b.now); CHECK(b.t.drive() == Drive::YIELDED);
    CHECK(b.t.set_mode(HOLD, b.now) == Refuse::OK); CHECK(b.t.drive() == Drive::YIELDED);
    b.t.disarm(b.now); CHECK(b.t.drive() == Drive::YIELDED);
    b.at(1080); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::BUSY);
    CHECK(b.t.release(b.now) == Refuse::OK); CHECK(b.t.engage(b.now) == Refuse::OK);
    Bench d; d.active(); d.at(1060); d.rc(1800); d.tick(); d.reopen(); d.at(1070); d.tick();
    CHECK(d.t.drive() == Drive::YIELDED);                          // nor does a new connection
}

TEST(the_zeros_after_a_stop_do_not_depend_on_commands) {
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick(); b.cmd(0.5f, 2);    // the publisher's last one
    b.got.clear();
    for (; b.now < 2000;) { b.at(b.now + 10); if (b.now % 50 == 0) b.good(HOLD); b.tick(); }
    CHECK(b.sps().size() >= 17); CHECK_EQ(b.moving(), 0);
}

// ---- 4. deadlines before new data -------------------------------------------------------------------------

TEST(a_command_gap_of_300_ms_is_a_stop) {
    for (uint64_t gap : {uint64_t(290), uint64_t(299), uint64_t(300), uint64_t(301), uint64_t(450), uint64_t(1005)}) {
        Bench b; b.active();                                       // the last command is of 1020
        for (uint64_t s = 1060; s < 1020 + gap; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
        b.at(1020 + gap); b.cmd(0.5f, 2);                          // it comes before the tick that would have noticed
        const size_t n = b.sps().size();
        for (int i = 0; i < 20; ++i) { b.at(b.now + 10); if (i % 5 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(b.now)); } b.tick(); }
        if (gap < 300) { CHECK(b.t.drive() == Drive::ACTIVE); CHECK(b.moving(n) > 0); }
        else {
            CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::CMD_HOLD), 1); CHECK_EQ(b.moving(n), 0);
            CHECK(b.cmds(176, float(HOLD)) >= 1); CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
        }
    }
}

TEST(a_paused_connector_does_not_drive_on) {
    for (uint64_t pause : {uint64_t(310), uint64_t(1200), uint64_t(6040)}) {
        Bench b; b.active(); b.at(1060); b.tick(); b.got.clear();
        // the process stood still; then everything that piled up is handled before the next tick
        b.at(1060 + pause); b.good(GUIDED); b.cmd(0.5f, 2); b.tick();
        for (int i = 0; i < 20; ++i) { b.at(b.now + 10); if (i % 5 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(b.now)); } b.tick(); }
        CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK(b.cmds(176, float(HOLD)) >= 1);
    }
}

TEST(a_pause_counts_although_commands_seem_to_flow) {
    Bench b; b.active(); b.at(1060); b.tick(); b.got.clear();
    for (uint64_t s = 1100; s <= 1500; s += 50) { b.at(s); b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); }   // no tick for 440 ms
    b.tick(); CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0);
}

TEST(data_carries_the_time_it_was_read) {
    Bench b; b.active();
    // the reader thread goes on while the control thread stands: 1060 ms old reports are not fresh ones
    b.at(1100); b.batching = true; b.rc(); b.ekf(); b.batching = false; b.deposit();
    b.at(2700); b.batching = true; b.hb(HOLD, true); b.att(); b.batching = false; b.deposit();
    b.tick();
    CHECK(b.t.drive() == Drive::IDLE);
    CHECK_EQ(b.t.state().rc_ms, uint64_t(1100)); CHECK_EQ(b.t.state().ekf_ms, uint64_t(1100));
    CHECK(!b.t.rc_fresh()); CHECK(b.t.engage(b.now) != Refuse::OK);
}

TEST(a_link_gap_is_noticed_although_the_link_is_back) {
    Bench b; b.active(); b.at(1060); b.tick();
    b.at(7100); b.good(GUIDED); b.tick();
    CHECK_EQ(b.count(Ev::LINK_STALE), 1); CHECK_EQ(b.count(Ev::LINK_DOWN), 1); CHECK(b.t.drive() == Drive::IDLE);
}

CHECK_MAIN()
