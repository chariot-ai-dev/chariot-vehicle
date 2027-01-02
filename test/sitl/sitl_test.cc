// sitl_test: the connector (mavcore::Terminator, Connector, Transport) against ArduRover SITL, in real time.
// Started by run_sitl.sh. Steps: heartbeat / link, state in, mode + arm, guided velocity out (straight,
// turn, reverse), command-loss (rule 1), Linux silent (rule 3a: ArduRover's own 3 s stop), mode changed by
// a ground station (rule 4), autopilot silent (rule 2: SIGSTOP of the SITL process), e-stop.
//   sitl_test --endpoint tcp:127.0.0.1:5760 [--gcs tcp:127.0.0.1:5762] [--sitl-pid N] [--nocompass]
#include <signal.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "mavcore/connector.hh"
#include "mavcore/odom_sample.hh"

using namespace mavcore;

namespace {

uint64_t now_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

int g_fail = 0, g_steps = 0;
uint64_t g_t0 = 0;
void step_(const char* name, bool ok, const std::string& detail = {}) {
    ++g_steps; if (!ok) ++g_fail;
    std::printf("[%6.1f s] %s %s%s%s\n", (now_ms() - g_t0) / 1000.0, ok ? "PASS" : "FAIL", name,
                detail.empty() ? "" : ": ", detail.c_str());
}
// the condition first, then the detail text (it usually prints what the condition waited for)
#define step(name, cond, ...) do { const bool ok_ = (cond); step_(name, ok_, std::string(__VA_ARGS__)); } while (0)
std::string fmt(const char* f, ...) {
    char b[256]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); return b;
}

struct Rig {
    Connector link;
    std::vector<Event> evs;
    Terminator t;
    uint32_t seq = 0;
    bool verbose = false;
    // the dated pose, as MavCtrl makes it: one per position sample
    Odometry odom{1}; chair::PoseAt pose; uint32_t last_boot = 0; int poses = 0; double longest = 0, oldest = 0, worst_clock = 0, future = 0;
    void dated() {
        const uint64_t now = now_ms(); const Ego e = t.ego(now);
        if (!e.valid || e.boot_ms == last_boot) return;
        last_boot = e.boot_ms; chair::PoseAt p;
        if (!odom.add(odom_sample(t, e, now), p)) return;
        const double old = double(now_ms()) - double(p.t_ns) * 1e-6;
        if (poses++ && p.epoch == pose.epoch) longest = std::fmax(longest, std::hypot(p.p.x - pose.p.x, p.p.y - pose.p.y));
        oldest = std::fmax(oldest, old); future = std::fmin(future, old); worst_clock = std::fmax(worst_clock, double(p.clock_err_ms)); pose = p;
    }
    explicit Rig(Config c)
        : t(c, link.channel(),
            [this](const Event& e) {
                evs.push_back(e);
                if (e.kind == Ev::STATUSTEXT) std::printf("           | %s\n", e.text.c_str());
                else if (verbose || e.kind != Ev::ACK)
                    std::printf("           . event %d code %u value %d %s\n", int(e.kind), e.code, e.value, e.text.c_str());
            }) {}
    // the test's own view of the vehicle while the connector stands still
    mav::Parser watch; mav::Attitude w_att; mav::LocalPositionNed w_pos;
    float watched_speed() const { return w_pos.vx * std::cos(w_att.yaw) + w_pos.vy * std::sin(w_att.yaw); }
    // Runs the connector for ms. tick = false: its control thread stands still and nothing is transmitted; the
    // reader goes on, what it reads waits for the control thread.
    void run(uint64_t ms, bool tick = true, const std::function<void()>& each = {}) {
        uint8_t buf[2048];
        for (uint64_t end = now_ms() + ms; now_ms() < end;) {
            const int n = link.transport.read(buf, sizeof buf, 5);
            if (n > 0) link.received(link.transport.connection(), now_ms(), buf, size_t(n));
            if (!tick) {
                if (n > 0) watch.feed(buf, size_t(n), [this](const mav::Frame& f) { mav::decode(f, w_att); mav::decode(f, w_pos); });
                continue;
            }
            link.service(t, false);
            if (each) each();
            link.service(t, true);
            dated();
        }
    }
    bool until(const std::function<bool()>& pred, uint64_t timeout_ms, const std::function<void()>& each = {}) {
        for (uint64_t end = now_ms() + timeout_ms; now_ms() < end;) { run(20, true, each); if (pred()) return true; }
        return pred();
    }
    void drive(float v, float w, uint64_t ms) {
        uint64_t last = 0;
        run(ms, true, [&] { if (now_ms() - last >= 50) { last = now_ms(); t.set_cmd(TwistCmd{float(v), float(w), last, ++seq}, last); } });
    }
    int count(Ev k) const { int c = 0; for (auto& e : evs) c += e.kind == k; return c; }
    // a stop stands until a heartbeat shows it; till then arm and engage are refused
    bool settled() { return until([&] { return t.health(now_ms()).stops == 0; }, 3000); }
    bool arm(uint64_t timeout_ms) {
        settled();
        for (uint64_t end = now_ms() + timeout_ms; now_ms() < end;) {
            const Refuse r = t.arm(now_ms());
            if (r != Refuse::OK) { std::printf("           . arm refused locally: %s\n", to_string(r)); run(1000); continue; }
            if (until([&] { return t.state().armed; }, 3000)) return true;
        }
        return false;
    }
    bool engage() {
        settled();
        const Refuse r = t.engage(now_ms());
        if (r != Refuse::OK) { std::printf("           . engage refused: %s\n", to_string(r)); return false; }
        return until([&] { return t.drive() == Drive::ACTIVE; }, 3000);
    }
};

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::string endpoint = "tcp:127.0.0.1:5760", gcs_ep;
    int sitl_pid = 0; bool nocompass = false, verbose = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--endpoint" && i + 1 < argc) endpoint = argv[++i];
        else if (a == "--gcs" && i + 1 < argc) gcs_ep = argv[++i];
        else if (a == "--sitl-pid" && i + 1 < argc) sitl_pid = std::atoi(argv[++i]);
        else if (a == "--nocompass") nocompass = true;
        else if (a == "-v") verbose = true;
    }
    g_t0 = now_ms();
    Config cfg; cfg.v_max = 1.5f; cfg.omega_max = 1.0f; cfg.timesync = true;
    Rig g(cfg); g.verbose = verbose;
    std::string err;
    bool opened = false;
    for (int i = 0; i < 50 && !opened; ++i) { opened = g.link.transport.open(endpoint, &err); if (!opened) usleep(200000); }
    step("transport open", opened, opened ? endpoint : err);
    if (!opened) return 1;
    const auto& vs = g.t.state();

    // 1. heartbeat, link, streams
    step("link UP (autopilot heartbeat)", g.until([&] { return g.t.link() == Link::UP; }, 30000),
         fmt("sysid %d compid %d mode %s", vs.vsysid, vs.vcompid, mode_name(vs.mode)));
    step("state in: attitude + EKF report + SYS_STATUS", g.until([&] { return vs.have_att && vs.have_ekf && vs.sensors_present; }, 10000),
         fmt("ekf flags 0x%x battery %.1f V rc channels %d", vs.ekf_flags, vs.battery_v, vs.rc_count));
    // 2. mode HOLD, the EKF position, arming
    step("set mode HOLD", g.t.set_mode(HOLD, now_ms()) == Refuse::OK && g.until([&] { return vs.mode == HOLD; }, 5000) && g.settled());
    step("engage refused while disarmed", g.t.engage(now_ms()) == Refuse::NOT_ARMED);
    if (!nocompass) {
        step("EKF position (GPS + compass)", g.until([&] { return g.t.ekf_position_ok() && g.t.ego(now_ms()).valid; }, 90000),
             fmt("ekf flags 0x%x gps fix %d sats %d", vs.ekf_flags, vs.gps_fix, vs.gps_sats));
    } else {
        g.until([&] { return vs.gps_fix >= 3; }, 60000); g.run(15000);
        step("no compass: the EKF has NO position before the chair moves (open point O1)", !g.t.ekf_position_ok(),
             fmt("ekf flags 0x%x gps fix %d", vs.ekf_flags, vs.gps_fix));
    }
    {   // the requested rates arrive
        const uint64_t f0 = g.t.health(now_ms()).rx.frames; const uint32_t b0 = vs.att_boot_ms; g.run(2000);
        const auto h = g.t.health(now_ms());
        step("streams at the requested rates", (h.rx.frames - f0) > 120 && vs.att_boot_ms - b0 > 1500,
             fmt("%llu frames in 2 s, crc errors %llu, seq gaps %llu, unknown %llu", (unsigned long long)(h.rx.frames - f0),
                 (unsigned long long)h.rx.crc_errors, (unsigned long long)h.rx.seq_gaps, (unsigned long long)h.rx.unknown));
        step("link clean (no checksum errors)", h.rx.crc_errors == 0);
    }

    step("arm (HOLD, sticks neutral, command zero)", g.arm(90000), fmt("armed %d", vs.armed));
    if (nocompass) {
        const Refuse r = g.t.engage(now_ms());
        step("no compass: engage refused by the connector (EKF)", r == Refuse::EKF, to_string(r));
        // ArduRover itself refuses GUIDED too
        g.t.set_mode(GUIDED, now_ms()); g.run(2500);
        step("no compass: ArduRover refuses GUIDED without a position", vs.mode != GUIDED, mode_name(vs.mode));
        g.t.disarm(now_ms()); g.until([&] { return !vs.armed; }, 5000);
        std::printf("%d steps, %d failed\n", g_steps, g_fail);
        return g_fail ? 1 : 0;
    }

    // 3. guided velocity out
    step("engage: GUIDED, commands flow", g.engage(), mode_name(vs.mode));
    step("the controller answers TIMESYNC", g.t.clock().asked_back() && g.t.clock().epoch() == 0, fmt("%d poses, clock error at most %.1f ms, slips %u", g.poses, g.worst_clock, g.t.clock().slips()));
    Ego e0 = g.t.ego(now_ms()); const chair::PoseAt p0 = g.pose; g.longest = g.oldest = g.future = g.worst_clock = 0; g.poses = 0;
    g.drive(1.0f, 0, 8000);
    Ego e1 = g.t.ego(now_ms());
    const double dist = std::hypot(e1.x - e0.x, e1.y - e0.y);
    step("straight 1.0 m/s for 8 s", std::fabs(e1.speed - 1.0) < 0.25 && dist > 5.0 && dist < 9.0,
         fmt("speed %.2f m/s, travelled %.1f m, heading %.2f rad", e1.speed, dist, e1.heading));
    step("heading east as spawned (ENU 0)", std::fabs(e1.heading) < 0.35, fmt("%.2f rad", e1.heading));
    step("moved along +x (east)", e1.x - e0.x > 4.0 && std::fabs(e1.y - e0.y) < 2.5, fmt("dx %.1f dy %.1f", e1.x - e0.x, e1.y - e0.y));
    double h0 = e1.heading;
    g.drive(0.6f, 0.4f, 5000);                          // + omega = left = heading grows
    Ego e2 = g.t.ego(now_ms());
    double dh = std::remainder(e2.heading - h0, 2 * M_PI);
    step("left turn 0.4 rad/s for 5 s", e2.yaw_rate > 0.2 && e2.yaw_rate < 0.6 && dh > 1.0 && dh < 2.6,
         fmt("yaw rate %.2f rad/s, heading change %.2f rad, speed %.2f", e2.yaw_rate, dh, e2.speed));
    h0 = e2.heading;
    g.drive(0.6f, -0.4f, 4000);
    Ego e3 = g.t.ego(now_ms());
    dh = std::remainder(e3.heading - h0, 2 * M_PI);
    step("right turn -0.4 rad/s for 4 s", e3.yaw_rate < -0.2 && dh < -0.8, fmt("yaw rate %.2f, heading change %.2f", e3.yaw_rate, dh));
    g.drive(0, 0, 2500);
    step("stop on zero command", std::fabs(g.t.ego(now_ms()).speed) < 0.15, fmt("speed %.2f", g.t.ego(now_ms()).speed));
    g.drive(-0.5f, 0, 5000);
    Ego e4 = g.t.ego(now_ms());
    step("reverse -0.5 m/s", e4.speed < -0.25 && e4.speed > -0.8, fmt("speed %.2f", e4.speed));
    g.drive(0, 0.5f, 4000);
    Ego e5 = g.t.ego(now_ms());
    step("turn in place 0.5 rad/s (skid steer)", e5.yaw_rate > 0.25 && std::fabs(e5.speed) < 0.2,
         fmt("yaw rate %.2f speed %.2f", e5.yaw_rate, e5.speed));

    {
        const double own = std::hypot(g.pose.p.x - p0.p.x, g.pose.p.y - p0.p.y), ekf = std::hypot(e5.x - e0.x, e5.y - e0.y);
        step("dated poses: one frame, no jump, none from the future", g.pose.epoch == p0.epoch && g.longest < 0.12 && g.future > -5 && g.poses > 500,
             fmt("%d poses, longest step %.3f m, age %.0f to %.0f ms, clock error at most %.1f ms, slips %u", g.poses, g.longest, g.future, g.oldest, g.worst_clock, g.t.clock().slips()));
        step("... and the way is the estimate's", std::fabs(own - ekf) < 0.5 + 0.1 * ekf, fmt("%.2f m, estimate %.2f m; held back %.2f m, %.3f rad", own, ekf, g.odom.held_m(), g.odom.held_rad()));
    }

    // 4. rule 1: the command stops
    g.drive(1.0f, 0, 4000);
    int hold0 = g.count(Ev::CMD_HOLD);
    g.run(150);
    step("rule 1: no command for 0.15 s -> still driving", g.t.drive() == Drive::ACTIVE && g.count(Ev::CMD_HOLD) == hold0);
    g.run(350);
    step("rule 1: 0.3 s -> HOLD requested, IDLE", g.t.drive() == Drive::IDLE && g.count(Ev::CMD_HOLD) == hold0 + 1 &&
         g.until([&] { return vs.mode == HOLD; }, 3000), mode_name(vs.mode));
    step("rule 1: the chair stands", g.until([&] { return std::fabs(g.t.ego(now_ms()).speed) < 0.1; }, 5000),
         fmt("speed %.2f", g.t.ego(now_ms()).speed));
    g.drive(1.0f, 0, 2000);
    step("rule 1: a new command alone does not resume", g.t.drive() == Drive::IDLE && vs.mode == HOLD &&
         std::fabs(g.t.ego(now_ms()).speed) < 0.1);

    // 5. rule 3a: Linux silent while driving: ArduRover stops by itself
    step("re-engage", g.engage());
    g.drive(1.0f, 0, 4000);
    const float v_before = g.t.ego(now_ms()).speed;
    g.run(2000, false);                                   // the control thread stands still: nothing is transmitted
    const float v_2s = g.watched_speed();
    g.run(3000, false);
    const float v_5s = g.watched_speed();
    step("rule 3a: Linux silent: ArduRover keeps the target < 3 s, then stops", v_before > 0.7f && v_2s > 0.5f && std::fabs(v_5s) < 0.15f,
         fmt("speed before %.2f, after 2 s %.2f, after 5 s %.2f (mode %s)", v_before, v_2s, v_5s, mode_name(vs.mode)));
    const int stale0 = g.count(Ev::LINK_STALE), sync0 = g.count(Ev::LINK_SYNC), up0 = g.count(Ev::LINK_UP);
    g.run(300);                                           // it wakes up: the pause itself ends the drive
    step("rule 3a: the woken connector does not resume", g.t.drive() != Drive::ACTIVE, to_string(g.t.drive()));
    g.until([&] { return vs.mode == HOLD && g.t.link() == Link::UP; }, 5000);
    step("rule 3a: one pause is one break of the link", g.t.link() == Link::UP && g.count(Ev::LINK_STALE) == stale0 + 1 &&
         g.count(Ev::LINK_SYNC) == sync0 + 1 && g.count(Ev::LINK_UP) == up0 + 1,
         fmt("stale %d sync %d up %d", g.count(Ev::LINK_STALE) - stale0, g.count(Ev::LINK_SYNC) - sync0, g.count(Ev::LINK_UP) - up0));

    // 6. rule 4: a ground station changes the mode
    if (!gcs_ep.empty()) {
        Transport gcs; std::string e;
        const bool ok = gcs.open(gcs_ep, &e);
        step("second MAVLink link (the operator's GCS)", ok, ok ? gcs_ep : e);
        if (ok) {
            step("re-engage", g.engage());
            g.drive(0.8f, 0, 3000);
            mav::CommandLong c; c.target_system = vs.vsysid; c.target_component = vs.vcompid;
            c.command = 176; c.param1 = 1; c.param2 = MANUAL;
            uint8_t b[mav::kMaxFrame]; size_t n = mav::encode_msg(255, 190, 0, c, b);
            gcs.write(b, n);
            const int guided_before = g.count(Ev::YIELD_MODE);
            uint8_t sink[4096];
            g.drive(0.8f, 0, 2500);
            while (gcs.read(sink, sizeof sink, 0) > 0) {}
            step("rule 4: operator set MANUAL -> the connector yields", g.t.drive() == Drive::YIELDED && g.count(Ev::YIELD_MODE) == guided_before + 1,
                 fmt("drive %s mode %s", to_string(g.t.drive()), mode_name(vs.mode)));
            const uint64_t sp = g.t.health(now_ms()).setpoints;
            g.drive(0.8f, 0, 3000);
            step("rule 4: no setpoints, mode left alone", g.t.health(now_ms()).setpoints == sp && vs.mode == MANUAL, mode_name(vs.mode));
            g.t.release(now_ms());
            step("back to HOLD on request", g.t.set_mode(HOLD, now_ms()) == Refuse::OK && g.until([&] { return vs.mode == HOLD; }, 3000));
        }
    }

    // 7. rule 2: the autopilot goes silent
    if (sitl_pid > 0) {
        step("re-engage", g.until([&] { return vs.armed; }, 100) && g.engage());
        g.drive(0.8f, 0, 3000);
        const int before = g.count(Ev::LINK_STALE);
        kill(sitl_pid, SIGSTOP);
        g.drive(0.8f, 0, 2500);
        step("rule 2: autopilot silent 2.5 s -> STALE, driving stopped, ego invalid",
             g.t.link() == Link::STALE && g.t.drive() == Drive::IDLE && !g.t.ego(now_ms()).valid && g.count(Ev::LINK_STALE) == before + 1,
             fmt("link %s drive %s", to_string(g.t.link()), to_string(g.t.drive())));
        kill(sitl_pid, SIGCONT);
        const uint64_t sp0 = g.t.health(now_ms()).setpoints;
        g.drive(0.8f, 0, 4000);
        step("rule 2: the link returns", g.t.link() == Link::UP, to_string(g.t.link()));
        g.drive(0.8f, 0, 4000);
        const uint64_t sp1 = g.t.health(now_ms()).setpoints;
        g.drive(0.8f, 0, 2000);
        step("rule 2: nothing is re-engaged", g.t.drive() == Drive::IDLE && g.t.health(now_ms()).setpoints == sp1,
             fmt("drive %s, setpoints during recovery %llu (zeros)", to_string(g.t.drive()), (unsigned long long)(sp1 - sp0)));
        step("rule 2: the chair stands, HOLD requested on return", g.until([&] { return std::fabs(g.t.ego(now_ms()).speed) < 0.1 && vs.mode == HOLD; }, 6000),
             fmt("speed %.2f mode %s", g.t.ego(now_ms()).speed, mode_name(vs.mode)));
    }

    // 8. e-stop
    if (!vs.armed) step("arm again", g.arm(30000));
    step("re-engage", g.engage());
    g.drive(1.0f, 0, 3000);
    const uint64_t t_e = now_ms();
    g.t.estop(t_e);
    const bool dis = g.until([&] { return !vs.armed && vs.mode == HOLD; }, 3000);
    step("e-stop: HOLD + disarmed", dis, fmt("after %llu ms (heartbeat-observed)", (unsigned long long)(now_ms() - t_e)));
    step("e-stop: latched (arm and engage refused)", g.t.arm(now_ms()) == Refuse::ESTOP && g.t.engage(now_ms()) == Refuse::ESTOP);
    g.drive(1.0f, 0, 2000);
    step("e-stop: the chair stands, commands ignored", std::fabs(g.t.ego(now_ms()).speed) < 0.1 && !vs.armed);
    g.t.release(now_ms());
    step("release -> IDLE, still disarmed", g.t.drive() == Drive::IDLE && !vs.armed);

    const auto h = g.t.health(now_ms());
    std::printf("rx frames %llu crc errors %llu seq gaps %llu unknown %llu dropped bytes %llu | tx frames %llu setpoints %llu ack timeouts %llu\n",
                (unsigned long long)h.rx.frames, (unsigned long long)h.rx.crc_errors, (unsigned long long)h.rx.seq_gaps,
                (unsigned long long)h.rx.unknown, (unsigned long long)h.rx.dropped_bytes, (unsigned long long)h.tx_frames,
                (unsigned long long)h.setpoints, (unsigned long long)h.ack_timeouts);
    std::printf("%d steps, %d failed\n", g_steps, g_fail);
    return g_fail ? 1 : 0;
}
