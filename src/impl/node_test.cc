// node_test: the two nodes as the process runs them (MavCtrl, MavLink, Theia's timer and mailboxes, the generated
// order of start and stop), against a scripted autopilot on a pseudo-terminal. No simulator, no supervisor: the
// process-group broadcasts find nobody, so what the nodes publish is checked on the mapping functions. Every case
// is a process of its own, since the hub and the parameters are one per process.
#include <fcntl.h>
#include <linux/tipc.h>
#include <poll.h>
#include <pty.h>
#include <sched.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "impl/mav_hub.hh"
#include "impl/mav_map.hh"
#include "lib/MavCtrl.hh"
#include "lib/MavLink.hh"
#include "mavproto/mav_frame.hh"
#include "test/check.hh"

using namespace ara::vehicle;
using mavcore::GUIDED; using mavcore::HOLD;

namespace {

void ms(int n) { std::this_thread::sleep_for(std::chrono::milliseconds(n)); }

// An armed rover in HOLD that obeys, 20 Hz telemetry, on the master side of a pseudo-terminal.
struct Process;
struct Rover {
    struct Got { uint32_t id; uint16_t cmd; float p2, vx; uint64_t ms; };
    int m = -1, sl = -1; std::string link;           // the endpoint is a symlink: a new terminal takes its place
    std::mutex mu; std::vector<Got> got;             // what arrived, in order
    std::atomic<uint32_t> mode{HOLD}; std::atomic<bool> armed{true}, run{true}, read_on{true}, talk{true};
    std::thread th;

    explicit Rover(std::string l) : link(std::move(l)) { plug(); th = std::thread([this] { loop(); }); }
    ~Rover() { run = false; th.join(); ::close(m); ::close(sl); ::unlink(link.c_str()); }
    void plug() {
        char name[128]; int nm = -1, ns = -1;
        CHECK(openpty(&nm, &ns, name, nullptr, nullptr) == 0);
        termios t{}; tcgetattr(ns, &t); cfmakeraw(&t); tcsetattr(ns, TCSANOW, &t);
        fcntl(nm, F_SETFL, O_NONBLOCK);
        ::unlink(link.c_str()); CHECK(::symlink(name, link.c_str()) == 0);
        std::lock_guard<std::mutex> l(mu);
        if (m >= 0) { ::close(m); ::close(sl); }
        m = nm; sl = ns;
    }
    void loop() {
        mav::Parser p; uint8_t seq = 0; uint64_t next = 0, hb = 0; int fd = -1;
        while (run) {
            std::lock_guard<std::mutex> l(mu);
            if (fd != m) { fd = m; p = mav::Parser(); }
            const uint64_t now = steady_ms();
            auto tx = [&](const auto& msg) {
                uint8_t b[mav::kMaxFrame]; const size_t k = mav::encode_msg(1, 1, seq++, msg, b);
                if (talk && ::write(m, b, k) < 0) {}
            };
            auto beat = [&] { mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = mode; h.system_status = 4;
                              h.base_mode = uint8_t(1 | (armed ? 0x80 : 0)); h.mavlink_version = 3; tx(h); hb = now; };
            if (now >= next) {
                next = now + 50;
                if (now - hb >= 250) beat();
                mav::RcChannels r; r.chancount = 8; r.chan1_raw = r.chan2_raw = r.chan3_raw = r.chan4_raw = 1500; tx(r);
                mav::EkfStatusReport e; e.flags = 0x33F; tx(e);
                mav::Attitude a; a.time_boot_ms = uint32_t(now); a.yawspeed = 0.4f; tx(a);
                mav::LocalPositionNed q; q.time_boot_ms = uint32_t(now); tx(q);
            }
            uint8_t b[2048]; ssize_t k = 0;
            while (read_on && (k = ::read(m, b, sizeof b)) > 0)
                p.feed(b, size_t(k), [&](const mav::Frame& f) {
                    Got g{f.msgid, 0, 0, 0, now};
                    if (f.msgid == mav::CommandLong::ID) {
                        const auto c = mav::CommandLong::unpack(f.payload); g.cmd = c.command; g.p2 = c.param2;
                        if (c.command == 176) mode = uint32_t(c.param2);
                        if (c.command == 400) armed = c.param1 > 0.5f;
                        mav::CommandAck a; a.command = c.command; tx(a);
                        if (c.command != 511) beat();
                    } else if (f.msgid == mav::SetPositionTargetLocalNed::ID) g.vx = mav::SetPositionTargetLocalNed::unpack(f.payload).vx;
                    got.push_back(g);
                });
            mu.unlock(); ms(1); mu.lock();
        }
    }
    // nobody empties the terminal, and it is full (zeros are no frame): from here the kernel takes nothing
    void block(uint32_t limit_ms, Process& p);
    std::vector<Got> since(uint64_t t0) { std::lock_guard<std::mutex> l(mu); std::vector<Got> o; for (auto& g : got) if (g.ms >= t0) o.push_back(g); return o; }
    int moving(uint64_t t0) { int n = 0; for (auto& g : since(t0)) n += g.vx != 0; return n; }
    int holds(uint64_t t0) { int n = 0; for (auto& g : since(t0)) n += g.cmd == 176 && g.p2 == float(HOLD); return n; }
};

// what the generated main does, in its order
struct Process {
    ::theia::runtime::TimerService timers;
    MavCtrl ctrl; MavLink link;
    uint32_t seq = 0;
    Process() { ::theia::runtime::set_process_timers(&timers); ctrl.start(); link.start(); }
    void stop() { ctrl.stop("signal"); link.stop("signal"); }
    MavReply ask(int kind, uint32_t mode = 0) {
        MavRequest q{}; q.kind = static_cast<decltype(q.kind)>(kind); q.mode = mode;
        const auto r = ::theia::runtime::call<MavReply>(ctrl, q, 0, 2000);
        CHECK(r.tag == ::theia::runtime::CallTag::Reply); return r.reply;
    }
    void drive(float v, int for_ms) {
        for (int i = 0; i < for_ms; i += 50) {
            MavDriveCmd c{}; c.ts_ms = steady_ms(); c.v = v; c.seq = ++seq; ::theia::runtime::cast(ctrl, c); ms(50);
        }
    }
    bool until(int link_state, int drive_state, int limit) {
        for (int i = 0; i < limit; i += 10) { const auto r = ask(0); if (int(r.link) == link_state && int(r.drive) == drive_state) return true; ms(10); }
        return false;
    }
    void active(Rover& r) {
        CHECK(until(2, 0, 3000)); CHECK_EQ(int(ask(4).refuse), 0); CHECK(until(2, 2, 2000));
        const uint64_t t0 = steady_ms(); drive(0.5f, 400); CHECK(r.moving(t0) > 3); CHECK(until(2, 2, 10));
    }
};

void Rover::block(uint32_t limit_ms, Process& p) {
    read_on = false;
    auto& tr = MavHub::instance().link.transport;
    for (const uint64_t end = steady_ms() + limit_ms; !tr.full() && steady_ms() < end; p.drive(0.5f, 50)) {
        const uint8_t zeros[1024] = {};
        std::lock_guard<std::mutex> l(mu);
        fcntl(sl, F_SETFL, O_NONBLOCK);
        while (::write(sl, zeros, sizeof zeros) > 0) {}
    }
    CHECK(tr.full());
}

// The case in a child, with parameters and (if the kernel lets us) a network, so a TIPC name table, of its own.
template <class F> void child(const std::string& params, F f) {
    std::fflush(stdout);
    const pid_t pid = ::fork();
    if (pid == 0) {
        if (::unshare(CLONE_NEWUSER | CLONE_NEWNET) != 0) std::puts("  note: no network namespace of its own");
        ::setenv("THEIA_PG_SUPERVISOR_INSTANCE", "987654", 1);        // nobody: this test never talks to a stack on this host
        char dir[256]; const char* t = std::getenv("TEST_TMPDIR"); if (!t) t = std::getenv("TMPDIR");
        std::snprintf(dir, sizeof dir, "%s/nodeXXXXXX", t ? t : "."); CHECK(::mkdtemp(dir) != nullptr);
        const std::string ep = std::string(dir) + "/tty", cfg = std::string(dir) + "/params.json";
        std::ofstream(cfg) << "{\"package\": \"x\", \"nodes\": {\"mav_ctrl\": {\"endpoint\": \"serial:" << ep << "\"" << params << "}}}";
        CHECK(::theia::runtime::get_config().load(cfg));
        const int before = check::failures();
        ::alarm(60);
        f(ep);
        ::unlink(cfg.c_str()); ::rmdir(dir);
        std::fflush(stdout); ::_exit(check::failures() > before ? 1 : 0);
    }
    int st = 0; ::waitpid(pid, &st, 0);
    CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);
}

}  // namespace

TEST(the_nodes_drive_and_stop) {
    child("", [](const std::string& ep) {
        Rover r(ep); Process p; p.active(r);
        const uint64_t t0 = steady_ms();
        CHECK_EQ(int(p.ask(5).refuse), 0); ms(200);
        CHECK(p.until(2, 0, 10)); CHECK(r.holds(t0) >= 1); CHECK_EQ(r.moving(steady_ms() - 150), 0);
        p.stop();
    });
}

TEST(a_new_terminal_does_not_drive_on) {
    child("", [](const std::string& ep) {
        Rover r(ep); Process p; p.active(r);
        const uint64_t t0 = steady_ms();
        r.mode = GUIDED; r.plug();                                   // the board's tty went and came
        for (int i = 0; i < 60; ++i) p.drive(0.5f, 50);              // the publisher never stops; the reader reopens after 1 s
        CHECK(p.until(2, 0, 3000));
        CHECK(r.holds(t0) >= 1); CHECK_EQ(r.moving(t0 + 100), 0);
        CHECK(MavHub::instance().reopens.load() >= 2);
        CHECK_EQ(int(p.ask(4).refuse), 0);                           // and a new engage works
        p.stop();
    });
}

TEST(a_stop_with_a_blocked_channel_leaves_first) {
    child("", [](const std::string& ep) {
        Rover r(ep); Process p; p.active(r);
        r.block(5000, p); p.drive(0.5f, 200);
        CHECK_EQ(int(p.ask(6).refuse), 0);                           // e-stop
        ms(300);
        const uint64_t open = steady_ms(); r.read_on = true; ms(500);
        const auto got = r.since(open);
        size_t stop = got.size(), last_move = 0, zeros = 0;
        for (size_t i = 0; i < got.size(); ++i) {
            if (got[i].cmd == 400 && stop == got.size()) stop = i;
            if (got[i].vx != 0) last_move = i;
            zeros += got[i].id == mav::SetPositionTargetLocalNed::ID && got[i].vx == 0;
        }
        CHECK(stop < got.size()); CHECK(last_move < stop); CHECK(zeros > 0);      // what the kernel had came before; then the stop
        CHECK(!r.armed); CHECK_EQ(r.mode.load(), uint32_t(HOLD)); CHECK(p.until(2, 5, 1000));
        p.stop();
    });
}

TEST(a_tick_that_comes_late_is_a_stop) {
    child("", [](const std::string& ep) {
        Rover r(ep); Process p; p.active(r);
        const uint64_t t0 = steady_ms();
        p.ctrl.enqueue([](::theia::runtime::GenServerBase*) { ms(400); });        // a handler that does not return
        p.drive(0.5f, 800);
        CHECK(p.until(2, 0, 10)); CHECK_EQ(r.moving(t0 + 420), 0); CHECK(r.holds(t0) >= 1);
        p.stop();
    });
}

TEST(the_end_of_the_process_stops_the_chair) {
    child("", [](const std::string& ep) {
        Rover r(ep);
        {
            Process p; p.active(r);
            const uint64_t t0 = steady_ms();
            p.stop();                                                // MavCtrl first, then MavLink, as the generated main does
            CHECK(steady_ms() - t0 < 500);
            ms(50);
            CHECK_EQ(r.holds(t0), 1); CHECK_EQ(r.mode.load(), uint32_t(HOLD));
            CHECK(!MavHub::instance().link.transport.is_open());
            ms(50); const auto n = r.since(0).size(); ms(100); CHECK_EQ(r.since(0).size(), n);           // nothing after it
        }                                                            // the nodes go before the timer service: no tick hits them
        ms(50);
    });
    child("", [](const std::string& ep) {                            // the other order, with the channel full
        Rover r(ep); Process p; p.active(r); r.block(5000, p);
        const uint64_t t0 = steady_ms(); p.link.stop("signal"); p.ctrl.stop("signal"); CHECK(steady_ms() - t0 < 500);
    });
    child("", [](const std::string& ep) {                            // not driving: it says nothing
        Rover r(ep); r.mode = 0; Process p; CHECK(p.until(2, 0, 3000));
        const uint64_t t0 = steady_ms(); p.stop(); ms(50);
        CHECK_EQ(r.holds(t0), 0); CHECK_EQ(r.mode.load(), 0u);
    });
}

TEST(a_device_that_fails_again_and_again_is_opened_once_a_second) {
    child("", [](const std::string& ep) {
        auto& hub = MavHub::instance(); std::atomic<bool> bad{false};
        hub.link.transport.set_io_for_test([&](int fd, void* b, size_t n) -> long { if (bad) { errno = EIO; return -1; } return ::read(fd, b, n); }, nullptr);
        Rover r(ep); Process p; p.active(r); const auto n0 = hub.reopens.load();
        bad = true; ms(2500); bad = false;
        const auto n = hub.reopens.load() - n0; CHECK(n >= 2 && n <= 4);
        CHECK(p.until(2, 0, 4000)); CHECK_EQ(r.mode.load(), uint32_t(HOLD));       // and it comes back, stopped
        p.stop();
    });
}

TEST(wrong_parameters_are_refused_by_the_node) {
    child(", \"decel_max\": 0", [](const std::string& ep) {
        Rover r(ep); r.armed = false; Process p; CHECK(p.until(2, 0, 3000));
        const auto a = p.ask(2); CHECK_EQ(int(a.refuse), 12); CHECK(std::string(a.reason) == std::string("CONFIG"));
        CHECK_EQ(int(p.ask(4).refuse), 12); CHECK(!r.armed); CHECK_EQ(int(p.ask(6).refuse), 0);
        p.stop();
    });
}

TEST(what_the_nodes_publish) {
    mavcore::Terminator t({}, nullptr, nullptr);
    auto rx = [&, seq = uint8_t(0)](const auto& m, uint64_t now) mutable { uint8_t b[mav::kMaxFrame]; t.on_bytes(b, mav::encode_msg(1, 1, seq++, m, b), now); };
    MavState s = state_message(t, 900);
    CHECK_EQ(s.samples, 0u); CHECK_EQ(s.mode, 0xFFFFFFFFu); CHECK(std::string(s.mode_name) == std::string("UNKNOWN"));
    CHECK(std::isnan(s.roll) && std::isnan(s.battery_v) && std::isnan(s.lat) && std::isnan(s.gps_hdop)); CHECK(!s.sticks_neutral);
    mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = HOLD; h.base_mode = 0x81; h.system_status = 3; rx(h, 1000);
    mav::Attitude a; a.time_boot_ms = 5000; a.yawspeed = 0.4f; rx(a, 1010);
    mav::LocalPositionNed q; q.time_boot_ms = 5000; q.x = 2; rx(q, 1010);
    mav::EkfStatusReport e; e.flags = 0x33F; rx(e, 1020);
    mav::SysStatus y; y.voltage_battery = 65535; y.current_battery = -1; y.battery_remaining = -1; rx(y, 1030);
    mav::ServoOutputRaw v; v.servo1_raw = 1400; rx(v, 1040);
    t.tick(1100);
    s = state_message(t, 1100);
    CHECK_EQ(s.samples, 1u + 2 + 16 + 32 + 128);
    CHECK_EQ(s.heartbeat_age_ms, 100u); CHECK_EQ(s.attitude_age_ms, 90u); CHECK_EQ(s.ekf_age_ms, 80u); CHECK_EQ(s.sys_age_ms, 70u); CHECK_EQ(s.servo_age_ms, 60u);
    CHECK_EQ(s.mode, 4u); CHECK(s.armed); CHECK(std::isnan(s.battery_v) && std::isnan(s.battery_a)); CHECK_EQ(s.servo[0], 1400u);
    const EgoState g = ego_message(t.ego(1100), 7, 1);
    CHECK_NEAR(g.yaw_rate, -0.4, 1e-6); CHECK_NEAR(g.y, 2, 1e-9); CHECK_EQ(g.tick, 7u);
    t.disconnected(1200); s = state_message(t, 1200);
    CHECK_EQ(s.samples, 0u); CHECK_EQ(s.mode, 0xFFFFFFFFu); CHECK(std::isnan(s.yaw)); CHECK_EQ(s.servo[0], 0u);
    CHECK_EQ(reply_message(mavcore::Refuse::OK, t).mode, 0xFFFFFFFFu);
    t.set_cmd(mavcore::SteerCmd{0, 0, 3, 1200, 1}, 1200);
    mavcore::Transport tr; const MavHealth x = health_message(t.health(1200), tr, 5, 2, 1200);
    CHECK_EQ(x.cmds_refused, uint64_t(1)); CHECK_EQ(int(x.last_cmd_refuse), 6); CHECK_EQ(x.rx_dropped_bytes, uint64_t(5));
    CHECK(std::string(x.config_error) == std::string());
}

CHECK_MAIN()
