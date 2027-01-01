// terminator_test: the connector's rules (README.md, "Rules") against a scripted autopilot,
// on a simulated clock.
#include <cmath>
#include <map>
#include <vector>

#include "mavcore/terminator.hh"
#include "test/check.hh"

using namespace mavcore;

namespace {

// a command made now
CmdRefuse twist(Terminator& t, float v, float w, uint32_t seq, uint64_t now) { return t.set_cmd(TwistCmd{v, w, now, seq}, now); }
CmdRefuse steer(Terminator& t, float v, float angle, uint32_t seq, uint64_t now) { return t.set_cmd(SteerCmd{v, angle, 0, now, seq}, now); }

// The part of ArduRover the connector talks to.
struct FakeRover {
    uint32_t mode = HOLD; bool armed = false;
    uint16_t ekf_flags = 0x33F;                 // attitude, velocities, positions
    uint16_t rc[8] = {1500, 1500, 1500, 1500, 1000, 1000, 1000, 1000}; uint8_t rc_count = 8;
    float n = 0, e = 0, yaw = 0, vn = 0, ve = 0, yawspeed = 0;
    bool silent = false, drop_acks = false, refuse_arm = false, refuse_mode = false, ignore_cmds = false;
    std::map<uint32_t, float> interval_us;      // SET_MESSAGE_INTERVAL as received
    std::map<uint32_t, uint64_t> last_tx;
    // what it received
    std::vector<mav::CommandLong> cmds; std::vector<uint64_t> cmd_ms;
    std::vector<mav::SetPositionTargetLocalNed> sps; uint64_t last_sp_ms = 0;
    // misdirected: to another address, or a mode without the custom-mode flag
    int hb_rx = 0, foreign_ids = 0, misdirected = 0; uint8_t hb_comp = 0, hb_sys = 0;
    uint8_t hb_type = 10; bool no_hb = false;
    mav::Parser parser; uint8_t seq = 0; uint64_t last_hb = 0; bool hb_sent = false;
    std::vector<uint8_t> out;

    template <class M> void tx(const M& m, uint8_t sys = 1, uint8_t comp = 1) {
        if (silent) return;
        uint8_t b[mav::kMaxFrame]; size_t k = mav::encode_msg(sys, comp, seq++, m, b);
        out.insert(out.end(), b, b + k);
    }
    void rx(const uint8_t* d, size_t k, uint64_t now) {
        parser.feed(d, k, [&](const mav::Frame& f) {
            if (f.msgid != mav::Heartbeat::ID && f.msgid != mav::SetPositionTargetLocalNed::ID &&
                f.msgid != mav::CommandLong::ID) ++foreign_ids;
            if (f.msgid == mav::Heartbeat::ID) { ++hb_rx; hb_comp = f.compid; hb_sys = f.sysid; }
            else if (f.msgid == mav::SetPositionTargetLocalNed::ID) {
                auto p = mav::SetPositionTargetLocalNed::unpack(f.payload);
                if (p.target_system != 1 || p.target_component != 1) { ++misdirected; return; }
                sps.push_back(p); last_sp_ms = now;
            } else if (f.msgid == mav::CommandLong::ID) {
                auto c = mav::CommandLong::unpack(f.payload);
                if (c.target_system != 1 || c.target_component != 1 || (c.command == 176 && c.param1 != 1)) { ++misdirected; return; }
                cmds.push_back(c); cmd_ms.push_back(now);
                if (ignore_cmds) return;
                uint8_t result = 0;
                if (c.command == 176) { if (refuse_mode) result = 4; else mode = uint32_t(c.param2); }
                else if (c.command == 400) {
                    if (c.param1 > 0.5f) { if (refuse_arm) result = 4; else armed = true; }
                    else armed = false;
                } else if (c.command == 511) interval_us[uint32_t(c.param1)] = c.param2;
                if (!drop_acks) { mav::CommandAck a; a.command = c.command; a.result = result; tx(a); }
            }
        });
    }
    void step(uint64_t now) {
        if (!no_hb && (!hb_sent || now - last_hb >= 1000)) {
            mav::Heartbeat hb; hb.type = hb_type; hb.autopilot = 3; hb.custom_mode = mode;
            hb.base_mode = uint8_t(0x01 | (armed ? 0x80 : 0)); hb.system_status = 4; hb.mavlink_version = 3;
            tx(hb); last_hb = now; hb_sent = true;
        }
        auto due = [&](uint32_t id) {
            auto it = interval_us.find(id);
            if (it == interval_us.end()) return false;
            if (now - last_tx[id] < uint64_t(it->second / 1000)) return false;
            last_tx[id] = now; return true;
        };
        if (due(mav::Attitude::ID)) { mav::Attitude a; a.time_boot_ms = uint32_t(now); a.yaw = yaw; a.yawspeed = yawspeed; tx(a); }
        if (due(mav::LocalPositionNed::ID)) {
            mav::LocalPositionNed p; p.time_boot_ms = uint32_t(now); p.x = n; p.y = e; p.vx = vn; p.vy = ve; tx(p);
        }
        if (due(mav::EkfStatusReport::ID)) { mav::EkfStatusReport k; k.flags = ekf_flags; tx(k); }
        if (due(mav::RcChannels::ID)) {
            mav::RcChannels r; r.chancount = rc_count; r.chan1_raw = rc[0]; r.chan2_raw = rc[1];
            r.chan3_raw = rc[2]; r.chan4_raw = rc[3]; tx(r);
        }
    }
    int count_cmd(uint16_t c, float p2 = -1) const {
        int k = 0;
        for (auto& x : cmds) if (x.command == c && (p2 < 0 || x.param2 == p2)) ++k;
        return k;
    }
};

struct Rig {
    uint64_t now;
    FakeRover r;
    std::vector<Event> evs;
    Terminator t;
    explicit Rig(Config c = {}, uint64_t t0 = 1000) : now(t0), t(c, [this](const uint8_t* d, size_t k) { r.rx(d, k, now); },
                                    [this](const Event& e) { evs.push_back(e); }) {}
    ~Rig() { CHECK_EQ(r.misdirected, 0); }
    void run(uint64_t ms) {
        for (uint64_t end = now + ms; now < end; now += 10) {
            r.step(now);
            if (!r.out.empty()) { auto o = std::move(r.out); r.out.clear(); t.on_bytes(o.data(), o.size(), now); }
            t.tick(now);
        }
    }
    int count(Ev k) const { int c = 0; for (auto& e : evs) c += e.kind == k; return c; }
    // link up, armed in HOLD, engaged in GUIDED
    void up() { run(1500); }
    void armed() { up(); CHECK(t.arm(now) == Refuse::OK); run(1200); }   // the next heartbeat shows it
    void engaged() { armed(); CHECK(t.engage(now) == Refuse::OK); run(1200); }
    uint32_t seq = 0;
    void drive(float v, float w, uint64_t ms) {
        for (uint64_t end = now + ms; now < end;) { twist(t, v, w, ++seq, now); run(50); }
    }
};

}  // namespace

TEST(link_comes_up_and_streams_are_requested) {
    Rig g;
    CHECK(g.t.link() == Link::DOWN);
    g.run(1500);
    CHECK(g.t.link() == Link::UP);
    CHECK_EQ(g.count(Ev::LINK_SYNC), 1); CHECK_EQ(g.count(Ev::LINK_UP), 1);
    CHECK_EQ(g.r.interval_us.size(), size_t(9));
    CHECK_NEAR(g.r.interval_us[mav::Attitude::ID], 40000, 1);
    CHECK_NEAR(g.r.interval_us[mav::LocalPositionNed::ID], 40000, 1);
    CHECK_NEAR(g.r.interval_us[mav::EkfStatusReport::ID], 200000, 1);
    CHECK_NEAR(g.r.interval_us[mav::BatteryStatus::ID], 1000000, 1);
    CHECK(g.r.hb_rx >= 1 && g.r.hb_rx <= 3);
    CHECK_EQ(int(g.r.hb_comp), 191); CHECK_EQ(int(g.r.hb_sys), 1);
    CHECK(g.r.sps.empty());                          // no setpoint without an engage
    CHECK_EQ(g.r.count_cmd(176), 0); CHECK_EQ(g.r.count_cmd(400), 0);   // and no mode / arm on its own
}

TEST(heartbeat_goes_out_even_without_an_autopilot) {
    Rig g; g.r.silent = true;
    g.run(3500);
    CHECK(g.t.link() == Link::DOWN);
    CHECK(g.r.hb_rx >= 3 && g.r.hb_rx <= 5);
}

TEST(ground_station_heartbeat_is_not_the_autopilot) {
    Rig g; g.r.silent = true;
    for (int i = 0; i < 5; ++i) {
        mav::Heartbeat hb; hb.type = 6; hb.autopilot = 8;            // a GCS, forwarded by ArduPilot
        uint8_t b[mav::kMaxFrame]; size_t k = mav::encode_msg(255, 190, uint8_t(i), hb, b);
        g.t.on_bytes(b, k, g.now); g.run(500);
    }
    CHECK(g.t.link() == Link::DOWN);
    CHECK_EQ(int(g.t.state().vsysid), 0);
}

TEST(state_is_decoded_and_ego_is_enu) {
    Rig g; g.r.n = 10; g.r.e = 5; g.r.yaw = 0; g.r.vn = 0.7f; g.r.yawspeed = 0.2f;
    g.run(2000);
    auto e = g.t.ego(g.now);
    CHECK(e.valid);
    CHECK_NEAR(e.x, 5, 1e-6); CHECK_NEAR(e.y, 10, 1e-6);
    CHECK_NEAR(e.heading, M_PI / 2, 1e-6);           // facing north = +y
    CHECK_NEAR(e.speed, 0.7, 1e-6);
    CHECK_NEAR(e.yaw_rate, -0.2, 1e-6);              // clockwise in NED = negative in ENU
    g.r.yaw = float(M_PI / 2); g.r.vn = 0; g.r.ve = -0.5f;   // facing east, moving west: reversing
    g.run(200);
    e = g.t.ego(g.now);
    CHECK_NEAR(e.heading, 0, 1e-6); CHECK_NEAR(e.speed, -0.5, 1e-6);
    CHECK_EQ(int(g.t.state().rc_count), 8); CHECK_EQ(int(g.t.state().rc[2]), 1500);
}

TEST(ego_invalid_without_ekf_position) {
    Rig g; g.r.ekf_flags = 0x1 | 0x80;               // attitude only, constant-position mode
    g.run(2000);
    CHECK(!g.t.ego(g.now).valid);
    CHECK(!g.t.ekf_position_ok());
}

TEST(arm_rules) {
    {   Rig g; CHECK(g.t.arm(g.now) == Refuse::LINK); }
    {   Rig g; g.r.mode = MANUAL; g.up(); CHECK(g.t.arm(g.now) == Refuse::MODE); }
    {   Rig g; g.r.rc[2] = 1700; g.up(); CHECK(g.t.arm(g.now) == Refuse::STICKS); }
    {   Rig g; g.r.ekf_flags = 0; g.up(); CHECK(g.t.arm(g.now) == Refuse::EKF); }
    {   Rig g; g.up(); twist(g.t, 0.3f, 0, 1, g.now); CHECK(g.t.arm(g.now) == Refuse::CMD_NOT_ZERO); }
    {   Rig g; g.up(); g.t.estop(g.now); CHECK(g.t.arm(g.now) == Refuse::ESTOP); }
    {   Config c; c.arm_needs_position = true; Rig g(c); g.r.ekf_flags = 0x1; g.up();
        CHECK(g.t.arm(g.now) == Refuse::EKF); }
    {   Rig g; g.r.ekf_flags = 0x1; g.up();           // attitude only: arming is allowed by default
        CHECK(g.t.arm(g.now) == Refuse::OK); g.run(300);
        CHECK(g.r.armed); g.run(1100); CHECK(g.t.state().armed);
        // the arm command is never forced
        for (auto& c : g.r.cmds) if (c.command == 400) CHECK_NEAR(c.param2, 0, 1e-9);
    }
}

TEST(arm_refused_by_autopilot_is_reported) {
    Rig g; g.r.refuse_arm = true; g.up();
    CHECK(g.t.arm(g.now) == Refuse::OK); g.run(1500);
    CHECK(!g.t.state().armed);
    bool seen = false;
    for (auto& e : g.evs) seen |= e.kind == Ev::ACK && e.code == 400 && e.value == 4;
    CHECK(seen);
    CHECK_EQ(g.r.count_cmd(400), 1);                 // an answered command is not repeated
}

TEST(engage_rules) {
    {   Rig g; g.up(); CHECK(g.t.engage(g.now) == Refuse::NOT_ARMED); }
    {   Rig g; g.r.ekf_flags = 0x1; g.armed(); g.run(1200); CHECK(g.t.engage(g.now) == Refuse::EKF); }
    {   Rig g; g.armed(); g.run(1200); g.r.rc[0] = 1300; g.run(300); CHECK(g.t.engage(g.now) == Refuse::STICKS); }
    {   Rig g; CHECK(g.t.engage(g.now) == Refuse::LINK); }
}

TEST(engage_then_commands_flow_as_guided_setpoints) {
    Rig g; g.engaged();
    CHECK(g.t.drive() == Drive::ACTIVE); CHECK_EQ(g.count(Ev::ENGAGED), 1);
    CHECK_EQ(g.r.mode, uint32_t(GUIDED));
    g.r.sps.clear();
    g.drive(0.5f, 0.4f, 2000);
    CHECK(g.t.drive() == Drive::ACTIVE);
    CHECK(g.r.sps.size() >= 35 && g.r.sps.size() <= 42);       // 20 Hz
    if (g.r.sps.empty()) return;
    const auto s = check::last(g.r.sps);
    CHECK_NEAR(s.vx, 0.5, 1e-5); CHECK_NEAR(s.yaw_rate, -0.4, 1e-5);
    CHECK_EQ(int(s.coordinate_frame), 8); CHECK_EQ(int(s.type_mask), 0x5C7);
    CHECK_EQ(int(s.target_system), 1); CHECK_EQ(int(s.target_component), 1);
    CHECK_NEAR(s.vy, 0, 1e-9); CHECK_NEAR(s.x, 0, 1e-9);
    // the slew: no step larger than accel_max * dt
    for (size_t i = 1; i < g.r.sps.size(); ++i) CHECK(std::fabs(g.r.sps[i].vx - g.r.sps[i - 1].vx) <= 1.0f * 0.06f);
}

TEST(commands_are_clamped_and_keep_their_curvature) {
    Rig g; g.engaged(); g.r.sps.clear();
    g.drive(5.0f, -9.0f, 3000);
    CHECK_NEAR(check::last(g.r.sps).vx, 5.0 / 9, 1e-5); CHECK_NEAR(check::last(g.r.sps).yaw_rate, 1.0, 1e-5);
    for (auto& s : g.r.sps) { CHECK(std::fabs(s.vx) <= 1.5f + 1e-6f); CHECK(std::fabs(s.yaw_rate) <= 1.0f + 1e-6f); }
    CHECK(g.t.health(g.now).clamped > 0);
    CHECK_EQ(g.count(Ev::CLAMPED), 1);                // the episode, not every command
    g.drive(-5.0f, 0, 3000);
    CHECK_NEAR(check::last(g.r.sps).vx, -1.5, 1e-5);
}

TEST(rule1_no_command_for_300_ms_is_hold) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1500);       // the last command is 50 ms old here
    size_t n0 = g.r.sps.size();
    g.run(250); CHECK(g.t.drive() == Drive::ACTIVE); CHECK_EQ(g.count(Ev::CMD_HOLD), 0);
    g.run(10);                                        // the tick at 300 ms
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.count(Ev::CMD_HOLD), 1); CHECK_EQ(g.count(Ev::CMD_STALE), 0);
    CHECK_EQ(g.r.mode, uint32_t(HOLD)); CHECK_NEAR(check::last(g.r.sps).vx, 0, 1e-9);
    for (auto& e : g.evs) if (e.kind == Ev::CMD_HOLD) CHECK_EQ(e.value, 300);
    // a new command does NOT resume: a new engage is needed
    g.run(1500); size_t n1 = g.r.sps.size();
    g.drive(0.5f, 0, 1000);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.r.sps.size(), n1); CHECK_EQ(g.r.mode, uint32_t(HOLD));
    for (size_t i = n0; i < g.r.sps.size(); ++i) CHECK(g.r.sps[i].vx <= 0.5f);
}

TEST(rule1_a_shorter_gap_drives_on) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    for (int i = 0; i < 5; ++i) { g.run(240); g.drive(0.5f, 0, 50); }      // 290 ms from command to command
    CHECK(g.t.drive() == Drive::ACTIVE); CHECK_NEAR(check::last(g.r.sps).vx, 0.5, 1e-5);
    CHECK_EQ(g.r.mode, uint32_t(GUIDED));
}

TEST(rule1_engaged_without_any_command_goes_back_to_hold) {
    Rig g; g.armed(); CHECK(g.t.engage(g.now) == Refuse::OK);
    g.run(3000);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.r.mode, uint32_t(HOLD));
    for (auto& s : g.r.sps) CHECK_NEAR(s.vx, 0, 1e-9);
}

TEST(old_and_repeated_commands_are_dropped) {
    Rig g; g.engaged();
    const TwistCmd c{0.5f, 0, g.now, 100};
    CHECK(g.t.set_cmd(c, g.now) == CmdRefuse::OK); g.run(100);
    CHECK(g.t.set_cmd(c, g.now) == CmdRefuse::ORDER);                                      // repeated
    CHECK(g.t.set_cmd(TwistCmd{0.9f, 0, c.ts_ms - 1, 101}, g.now) == CmdRefuse::ORDER);            // older, whatever its number
    CHECK(g.t.set_cmd(TwistCmd{0.9f, 0, c.ts_ms, 99}, g.now) == CmdRefuse::ORDER);
    g.run(100);
    for (auto& s : g.r.sps) CHECK(s.vx <= 0.5f + 1e-6f);
    g.run(120);                                       // and they do not refresh the command either
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.count(Ev::CMD_HOLD), 1);
}

TEST(non_finite_command_is_ignored) {
    Rig g; g.engaged();
    twist(g.t, NAN, 0, 1, g.now); twist(g.t, 0.2f, INFINITY, 2, g.now);
    g.run(200);
    for (auto& s : g.r.sps) { CHECK(std::isfinite(s.vx) && std::isfinite(s.yaw_rate)); CHECK_NEAR(s.vx, 0, 1e-9); }
}

TEST(ackermann_command_becomes_a_yaw_rate) {
    Rig g; g.engaged(); g.r.sps.clear();
    for (int i = 0; i < 40; ++i) { steer(g.t, 0.5f, 0.3f, ++g.seq, g.now); g.run(50); }
    CHECK_NEAR(check::last(g.r.sps).vx, 0.5, 1e-5);
    CHECK_NEAR(check::last(g.r.sps).yaw_rate, -0.5 * std::tan(0.3) / 0.6, 1e-5);   // steer + left = yaw rate - (NED)
}

TEST(signs_forward_reverse_and_in_place) {
    auto out = [](float v, float steer_or_w, bool ack) {
        Rig g; g.engaged();
        for (int i = 0; i < 40; ++i) {
            if (ack) steer(g.t, v, steer_or_w, ++g.seq, g.now); else twist(g.t, v, steer_or_w, ++g.seq, g.now);
            g.run(50);
        }
        CHECK(g.t.drive() == Drive::ACTIVE);
        return check::last(g.r.sps);
    };
    const double w = 0.5 * std::tan(0.3) / 0.6;
    auto s = out(0.5f, 0.3f, true);  CHECK_NEAR(s.vx, 0.5, 1e-5);  CHECK_NEAR(s.yaw_rate, -w, 1e-5);
    s = out(-0.5f, 0.3f, true);      CHECK_NEAR(s.vx, -0.5, 1e-5); CHECK_NEAR(s.yaw_rate, w, 1e-5);     // reversing turns the other way
    s = out(0, 0.3f, true);          CHECK_NEAR(s.vx, 0, 1e-9);    CHECK_NEAR(s.yaw_rate, 0, 1e-9);
    s = out(0, 0.4f, false);         CHECK_NEAR(s.vx, 0, 1e-9);    CHECK_NEAR(s.yaw_rate, -0.4, 1e-5);  // a twist turns in place
    s = out(0, -0.4f, false);        CHECK_NEAR(s.yaw_rate, 0.4, 1e-5);
    s = out(-0.5f, 0.4f, false);     CHECK_NEAR(s.vx, -0.5, 1e-5); CHECK_NEAR(s.yaw_rate, -0.4, 1e-5);
}

TEST(rule2_autopilot_silent) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.silent = true;
    int modes_before = g.r.count_cmd(176), arms_before = g.r.count_cmd(400);
    g.drive(0.5f, 0, 1400);
    CHECK(g.t.link() == Link::UP);                    // 1.4 s of silence is not yet stale
    g.drive(0.5f, 0, 800);
    CHECK(g.t.link() == Link::STALE); CHECK_EQ(g.count(Ev::LINK_STALE), 1);
    CHECK(g.t.drive() == Drive::IDLE);
    CHECK(!g.t.ego(g.now).valid);
    CHECK_NEAR(check::last(g.r.sps).vx, 0, 1e-9);           // zeros go out although commands still arrive
    g.drive(0.5f, 0, 4000);
    CHECK(g.t.link() == Link::DOWN); CHECK_EQ(g.count(Ev::LINK_DOWN), 1);
    // recovery: the link comes back, nothing is re-engaged, nothing is armed or mode-switched
    g.r.silent = false; g.r.interval_us.clear();
    size_t n = g.r.sps.size();
    g.drive(0.5f, 0, 3000);
    CHECK(g.t.link() == Link::UP);
    CHECK_EQ(g.r.interval_us.size(), size_t(9));      // streams requested again
    CHECK(g.t.drive() == Drive::IDLE);
    CHECK_EQ(g.r.sps.size(), n);
    CHECK_EQ(g.r.count_cmd(176, GUIDED), 1); CHECK_EQ(g.r.count_cmd(400), arms_before);
    (void)modes_before;
}

TEST(rule2_short_silence_then_hold_is_requested_on_return) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.silent = true; g.drive(0.5f, 0, 2500);
    CHECK(g.t.link() == Link::STALE);
    CHECK_EQ(g.r.mode, uint32_t(HOLD));                 // one-way loss: the rover still hears, HOLD went out at once
    g.r.mode = GUIDED;                                  // (as if it had not heard)
    g.r.silent = false; g.drive(0.5f, 0, 2500);
    CHECK(g.t.link() == Link::UP); CHECK(g.t.drive() == Drive::IDLE);
    CHECK_EQ(g.r.mode, uint32_t(HOLD));                 // the connector leaves the mode it had asked for
    CHECK_EQ(g.r.count_cmd(176, GUIDED), 1); CHECK(g.r.armed);
}

TEST(a_foreign_guided_mode_is_left_alone) {
    Rig g; g.r.mode = GUIDED; g.r.armed = true;         // someone else's GUIDED (the operator's GCS)
    g.run(4000);
    CHECK(g.t.link() == Link::UP); CHECK_EQ(g.r.mode, uint32_t(GUIDED));
    CHECK_EQ(g.r.count_cmd(176), 0); CHECK(g.r.sps.empty());
}

TEST(rule4_mode_changed_by_someone_else) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    int guided_reqs = g.r.count_cmd(176, GUIDED);
    g.r.mode = MANUAL;                                // the operator, over ELRS
    g.drive(0.5f, 0, 1100);                           // the next heartbeat shows it
    CHECK(g.t.drive() == Drive::YIELDED); CHECK_EQ(g.count(Ev::YIELD_MODE), 1);
    size_t n = g.r.sps.size();
    g.drive(0.5f, 0, 3000);
    CHECK_EQ(g.r.sps.size(), n);                      // setpoints stopped at once
    CHECK_EQ(g.r.count_cmd(176, GUIDED), guided_reqs);   // GUIDED not asked again
    CHECK_EQ(g.r.mode, uint32_t(MANUAL));             // and the operator's mode is left alone
    // a new engage needs a release AND the operator's hand-back (HOLD): never out of MANUAL by itself
    CHECK(g.t.engage(g.now) == Refuse::BUSY);
    CHECK(g.t.release(g.now) == Refuse::OK);
    CHECK(g.t.engage(g.now) == Refuse::MODE);
    g.r.mode = HOLD; g.run(1100);
    CHECK(g.t.engage(g.now) == Refuse::OK);
}

TEST(rule4_disarmed_while_driving) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.armed = false;
    g.drive(0.5f, 0, 1100);
    CHECK(g.t.drive() == Drive::YIELDED); CHECK_EQ(g.count(Ev::YIELD_DISARMED), 1);
    CHECK_EQ(g.r.count_cmd(400), 1);                  // never re-armed by the connector
}

TEST(rule6_operator_sticks_in_guided) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.rc[2] = 1800;
    g.drive(0.5f, 0, 600);
    CHECK(g.t.drive() == Drive::YIELDED); CHECK_EQ(g.count(Ev::YIELD_STICKS), 1);
    CHECK_EQ(g.r.mode, uint32_t(HOLD));
    CHECK_NEAR(check::last(g.r.sps).vx, 0, 1e-9);
    CHECK_EQ(g.r.foreign_ids, 0);                     // nothing but heartbeat, COMMAND_LONG, setpoint was ever sent
}

TEST(rule6_no_rc_receiver_means_no_stick_veto) {
    Rig g; g.r.rc_count = 0; g.r.rc[2] = 0;
    g.engaged();
    CHECK(g.t.drive() == Drive::ACTIVE);
}

TEST(estop_zero_hold_forced_disarm_latched) {
    Rig g; g.engaged(); g.drive(0.8f, 0, 1500);
    g.t.estop(g.now);
    g.run(100);
    CHECK_NEAR(check::last(g.r.sps).vx, 0, 1e-9);           // zero at once, no slew
    g.run(400);
    CHECK(!g.r.armed); CHECK_EQ(g.r.mode, uint32_t(HOLD));
    bool forced = false;
    for (auto& c : g.r.cmds) forced |= c.command == 400 && c.param1 == 0 && c.param2 == 21196.0f;
    CHECK(forced);
    CHECK(g.t.drive() == Drive::ESTOP);
    g.drive(0.8f, 0, 1500);
    CHECK(g.t.drive() == Drive::ESTOP);
    for (size_t i = g.r.sps.size() - 10; i < g.r.sps.size(); ++i) CHECK_NEAR(g.r.sps[i].vx, 0, 1e-9);
    CHECK(g.t.arm(g.now) == Refuse::ESTOP); CHECK(g.t.engage(g.now) == Refuse::ESTOP);
    CHECK(g.t.set_mode(GUIDED, g.now) == Refuse::ESTOP);
    g.t.disengage(g.now); CHECK(g.t.drive() == Drive::ESTOP);
    CHECK(g.t.release(g.now) == Refuse::OK);
    CHECK(g.t.drive() == Drive::IDLE); CHECK(!g.r.armed);     // released, still disarmed
}

TEST(estop_is_repeated_until_the_autopilot_obeys) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 500);
    g.r.ignore_cmds = true;
    g.t.estop(g.now); g.run(2000);
    CHECK(g.r.armed);
    int n = 0; for (auto& c : g.r.cmds) n += c.command == 400 && c.param2 == 21196.0f;
    CHECK(n >= 3);
    g.r.ignore_cmds = false; g.run(700);
    CHECK(!g.r.armed); CHECK_EQ(g.r.mode, uint32_t(HOLD));
    int m = 0; for (auto& c : g.r.cmds) m += c.command == 400 && c.param2 == 21196.0f;
    g.run(3000);
    int m2 = 0; for (auto& c : g.r.cmds) m2 += c.command == 400 && c.param2 == 21196.0f;
    CHECK(m2 - m <= 2);                                // and stops repeating once obeyed
}

TEST(estop_with_the_link_down_acts_when_it_returns) {
    Rig g; g.r.armed = true; g.r.mode = GUIDED; g.r.silent = true;
    g.run(500); g.t.estop(g.now); g.run(500);
    g.r.silent = false; g.run(2500);
    CHECK(!g.r.armed); CHECK_EQ(g.r.mode, uint32_t(HOLD));
}

TEST(unanswered_command_is_retried_then_reported) {
    Rig g; g.up(); g.r.drop_acks = true; g.r.ignore_cmds = true; g.r.cmds.clear();
    g.r.mode = MANUAL; g.run(1100);
    CHECK(g.t.set_mode(HOLD, g.now) == Refuse::OK);    // the safe direction is repeated
    g.run(2500);
    CHECK_EQ(g.r.count_cmd(176), 4);                   // 0, 0.5, 1 and 2 s after the request
    std::vector<int> conf; for (auto& c : g.r.cmds) if (c.command == 176) conf.push_back(c.confirmation);
    CHECK(conf == std::vector<int>({0, 1, 2, 3}));
    int to = 0; for (auto& e : g.evs) to += e.kind == Ev::ACK_TIMEOUT && e.code == 176;
    CHECK_EQ(to, 1);
}

TEST(set_mode_only_hold_guided_manual) {
    Rig g; g.up();
    CHECK(g.t.set_mode(AUTO, g.now) == Refuse::MODE); CHECK(g.t.set_mode(RTL, g.now) == Refuse::MODE);
    CHECK(g.t.set_mode(MANUAL, g.now) == Refuse::OK); g.run(300);
    CHECK_EQ(g.r.mode, uint32_t(MANUAL));
}

TEST(set_mode_guided_alone_does_not_start_setpoints) {
    Rig g; g.armed(); CHECK(g.t.set_mode(GUIDED, g.now) == Refuse::OK);
    g.drive(0.5f, 0, 1500);
    CHECK(g.t.drive() == Drive::IDLE); CHECK(g.r.sps.empty());
}

TEST(disengage_zero_and_hold) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.t.disengage(g.now); g.run(300);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.r.mode, uint32_t(HOLD));
    CHECK_NEAR(check::last(g.r.sps).vx, 0, 1e-9); CHECK(g.r.armed);   // disengage does not disarm
    g.run(1500); size_t n = g.r.sps.size(); g.run(1000);
    CHECK_EQ(g.r.sps.size(), n);
}

TEST(autopilot_reboot_streams_requested_again) {
    Rig g; g.up(); g.run(2000);
    g.r.interval_us.clear();                          // the reboot forgot them; heartbeats go on
    g.run(6000);
    CHECK_EQ(g.r.interval_us.size(), size_t(9));
    CHECK(g.t.ego(g.now).valid);
}

TEST(health_reports_counters) {
    Rig g; g.engaged(); g.drive(0.3f, 0, 500);
    auto h = g.t.health(g.now);
    CHECK(h.link == Link::UP); CHECK(h.drive == Drive::ACTIVE);
    CHECK(h.rx.frames > 100); CHECK_EQ(h.rx.crc_errors, uint64_t(0)); CHECK_EQ(h.rx.seq_gaps, uint64_t(0));
    CHECK(h.setpoints > 5); CHECK(h.hb_age_ms <= 1010);
}

// ---- edge cases -----------------------------------------------------
static int nonzero_sps(const FakeRover& r, size_t from = 0) {
    int n = 0; for (size_t i = from; i < r.sps.size(); ++i) n += r.sps[i].vx != 0 || r.sps[i].yaw_rate != 0; return n;
}

TEST(engage_refused_by_autopilot_ends_at_once_and_a_foreign_guided_is_not_adopted) {
    Rig g; g.armed(); g.r.refuse_mode = true;
    CHECK(g.t.engage(g.now) == Refuse::OK);
    g.drive(0.5f, 0, 300);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.count(Ev::ENGAGE_FAILED), 1);
    g.drive(0.5f, 0, 60000);                              // the gate keeps publishing for a minute
    CHECK(g.t.drive() == Drive::IDLE);
    g.r.refuse_mode = false; g.r.mode = GUIDED;           // the operator's GCS selects GUIDED
    g.drive(0.5f, 0, 5000);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(nonzero_sps(g.r), 0);
    CHECK_EQ(g.r.count_cmd(176, GUIDED), 1); CHECK_EQ(g.r.mode, uint32_t(GUIDED));
}

TEST(engage_unanswered_times_out_while_commands_flow) {
    Rig g; g.armed(); g.r.ignore_cmds = true;
    CHECK(g.t.engage(g.now) == Refuse::OK);
    g.drive(0.5f, 0, 2900); CHECK(g.t.drive() == Drive::ENGAGING);
    g.drive(0.5f, 0, 300);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.count(Ev::ENGAGE_FAILED), 1);
    CHECK_EQ(g.r.count_cmd(176, GUIDED), 1);              // GUIDED is asked once, never repeated blindly
    g.r.ignore_cmds = false; g.r.mode = GUIDED;
    g.drive(0.5f, 0, 5000);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(nonzero_sps(g.r), 0); CHECK_EQ(g.t.pending_commands(), size_t(0));
}

TEST(engage_ack_lost_but_guided_shown_is_accepted) {
    Rig g; g.armed(); g.r.drop_acks = true;
    CHECK(g.t.engage(g.now) == Refuse::OK);
    g.drive(0.5f, 0, 2000);
    CHECK(g.t.drive() == Drive::ACTIVE); CHECK_EQ(g.r.count_cmd(176, GUIDED), 1);
}

TEST(a_command_from_before_active_never_moves_the_chair) {
    Rig g; g.armed();
    CHECK(g.t.engage(g.now) == Refuse::OK);
    twist(g.t, 1.0f, 0, 1, g.now);                       // one command, then the publisher dies
    g.run(4000);
    CHECK_EQ(nonzero_sps(g.r), 0);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.r.mode, uint32_t(HOLD));
}

TEST(lost_arm_ack_then_disarm_stays_disarmed) {
    Rig g; g.up(); g.r.drop_acks = true;
    CHECK(g.t.arm(g.now) == Refuse::OK); g.run(100); CHECK(g.r.armed);
    g.r.drop_acks = false;
    CHECK(g.t.disarm(g.now) == Refuse::OK);
    g.run(5000);
    CHECK(!g.r.armed);
    int arms = 0; for (auto& c : g.r.cmds) arms += c.command == 400 && c.param1 > 0.5f;
    CHECK_EQ(arms, 1);
}

TEST(lost_guided_ack_then_disengage_ends_in_hold) {
    Rig g; g.armed(); g.r.drop_acks = true;
    CHECK(g.t.engage(g.now) == Refuse::OK); g.run(100);
    g.r.drop_acks = false;
    g.t.disengage(g.now); g.run(5000);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.r.mode, uint32_t(HOLD)); CHECK_EQ(g.r.count_cmd(176, GUIDED), 1);
}

TEST(an_arm_is_sent_once) {
    Rig g; g.up(); g.r.ignore_cmds = true; g.r.cmds.clear();
    CHECK(g.t.arm(g.now) == Refuse::OK); g.run(3000);
    CHECK_EQ(g.r.count_cmd(400), 1); CHECK_EQ(g.count(Ev::ACK_TIMEOUT), 1);
}

TEST(stamps_ahead_of_the_tick_do_not_underflow) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 500);
    for (int i = 0; i < 100; ++i) {                        // rx stamped 2..50 ms ahead of the tick's clock
        g.r.step(g.now);
        if (!g.r.out.empty()) { auto o = std::move(g.r.out); g.r.out.clear(); g.t.on_bytes(o.data(), o.size(), g.now + 2 + i % 49); }
        twist(g.t, 0.5f, 0, ++g.seq, g.now + 30);
        g.t.tick(g.now); g.now += 10;
    }
    CHECK(g.t.link() == Link::UP); CHECK(g.t.drive() == Drive::ACTIVE);
    Rig h; h.up();
    twist(h.t, 0.8f, 0, 1, h.now + 2);
    CHECK(h.t.arm(h.now) == Refuse::CMD_NOT_ZERO);
}

TEST(clock_starting_at_zero_estop_goes_out_at_once) {
    Rig g({}, 0); g.r.armed = true; g.r.mode = GUIDED;
    g.run(100);
    g.t.estop(g.now);
    int forced = 0; for (auto& c : g.r.cmds) forced += c.command == 400 && c.param2 == 21196.0f;
    CHECK_EQ(forced, 1); CHECK(!g.r.armed);
}

TEST(only_our_rover_is_the_autopilot) {
    Rig g; g.r.silent = true;
    auto hb = [&](uint8_t sys, uint8_t comp, uint8_t type, uint8_t ap) {
        mav::Heartbeat h; h.type = type; h.autopilot = ap; h.custom_mode = 4;
        uint8_t b[mav::kMaxFrame]; size_t k = mav::encode_msg(sys, comp, 0, h, b); g.t.on_bytes(b, k, g.now);
    };
    hb(7, 1, 2, 3); g.run(100);                            // another vehicle (a quadrotor), forwarded
    hb(1, 1, 2, 3); g.run(100);                            // our system id but not a rover
    hb(1, 190, 10, 3); g.run(100);                         // not the autopilot component
    CHECK(g.t.link() == Link::DOWN); CHECK_EQ(int(g.t.state().vsysid), 0);
    g.r.silent = false; g.run(1500);
    CHECK(g.t.link() == Link::UP); CHECK_EQ(int(g.t.state().vsysid), 1);
    for (auto& c : g.r.cmds) CHECK_EQ(int(c.target_system), 1);
    hb(7, 1, 10, 3); g.run(1100);                          // a second rover's heartbeat mid-run: ignored
    CHECK_EQ(int(g.t.state().vsysid), 1); CHECK_EQ(g.t.state().mode, uint32_t(HOLD));
}

TEST(rc_stream_stopping_while_driving_stops_the_chair) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.ignore_cmds = true;                                // and the re-request is not honoured either
    g.r.interval_us.erase(mav::RcChannels::ID); g.r.rc[2] = 1900;
    g.drive(0.5f, 0, 2500);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.count(Ev::DATA_STALE), 1);
    CHECK(!g.t.sticks_neutral());                          // unknown is not neutral
    size_t n = g.r.sps.size(); g.drive(0.5f, 0, 2000);
    CHECK_EQ(nonzero_sps(g.r, n), 0);
    CHECK(g.t.engage(g.now) != Refuse::OK);
}

TEST(ekf_stream_stopping_while_driving_stops_the_chair) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.ignore_cmds = true; g.r.interval_us.erase(mav::EkfStatusReport::ID);
    g.drive(0.5f, 0, 2500);
    CHECK(g.t.drive() == Drive::IDLE); CHECK_EQ(g.count(Ev::DATA_STALE), 1); CHECK(!g.t.ekf_position_ok());
}

TEST(arm_and_engage_need_fresh_rc_and_ekf_reports) {
    {   Rig g; g.up(); g.r.ignore_cmds = true; g.r.interval_us.erase(mav::RcChannels::ID); g.run(2500);
        CHECK(g.t.arm(g.now) == Refuse::STALE_DATA); }
    {   Rig g; g.up(); g.r.ignore_cmds = true; g.r.interval_us.erase(mav::EkfStatusReport::ID); g.run(2500);
        CHECK(g.t.arm(g.now) == Refuse::STALE_DATA); }
    {   Config c; c.hz_rc = 0; Rig g(c); g.engaged(); CHECK(g.t.drive() == Drive::ACTIVE); }   // RC not requested: no veto
}

TEST(a_single_missing_stream_is_requested_again) {
    Rig g; g.up(); g.run(1000);
    g.r.interval_us.erase(mav::RcChannels::ID);
    g.run(6000);
    CHECK(g.r.interval_us.count(mav::RcChannels::ID) == 1); CHECK(g.t.rc_fresh());
}

TEST(requests_while_down_do_not_pile_up_or_fire_later) {
    Rig g; g.up(); g.r.silent = true; g.run(7000);
    CHECK(g.t.link() == Link::DOWN);
    for (int i = 0; i < 100000; ++i) { g.t.disengage(g.now); CHECK(g.t.disarm(g.now) == Refuse::LINK); }
    CHECK(g.t.pending_commands() <= 2);
    g.r.cmds.clear(); g.r.mode = MANUAL; g.r.armed = true; g.r.silent = false;      // the operator drives
    g.run(4000);
    CHECK(g.t.link() == Link::UP);
    CHECK_EQ(g.r.count_cmd(176), 0); CHECK_EQ(g.r.count_cmd(400), 0);
    CHECK_EQ(g.r.mode, uint32_t(MANUAL)); CHECK(g.r.armed);
}

TEST(disengage_when_not_driving_sends_no_mode) {
    Rig g; g.r.mode = MANUAL; g.up(); g.r.cmds.clear();
    for (int i = 0; i < 50; ++i) { g.t.disengage(g.now); g.run(20); }
    CHECK_EQ(g.r.count_cmd(176), 0); CHECK_EQ(g.r.mode, uint32_t(MANUAL));
}

TEST(release_waits_for_the_estop_to_be_seen) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 500);
    g.r.ignore_cmds = true;                                // the e-stop frames are lost
    g.t.estop(g.now); g.run(20);
    CHECK(g.t.release(g.now) == Refuse::ESTOP); CHECK(g.t.drive() == Drive::ESTOP);
    g.run(3000); CHECK(g.t.release(g.now) == Refuse::ESTOP);
    g.r.ignore_cmds = false; g.run(1700);
    CHECK(g.t.estop_confirmed()); CHECK(!g.r.armed);
    CHECK(g.t.release(g.now) == Refuse::OK); CHECK(g.t.drive() == Drive::IDLE);
}

TEST(estop_called_every_tick_is_one_until_it_is_confirmed) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 500); g.r.cmds.clear();
    for (int i = 0; i < 300 && !g.t.estop_confirmed(); ++i) { g.t.estop(g.now); g.run(10); }
    CHECK(g.t.estop_confirmed());
    int forced = 0; for (auto& c : g.r.cmds) forced += c.command == 400 && c.param2 == 21196.0f;
    CHECK(forced >= 1 && forced <= 4);                     // until the next heartbeat confirms, then silence
    CHECK_EQ(g.count(Ev::ESTOP), 1);
    CHECK_EQ(g.r.interval_us.size(), size_t(9)); CHECK(g.t.ego(g.now).valid);     // the streams survive
}

TEST(a_confirmed_estop_leaves_the_operator_alone) {
    Rig g; g.engaged(); g.t.estop(g.now); g.run(1500); CHECK(g.t.estop_confirmed());
    g.r.cmds.clear(); g.r.mode = MANUAL; g.r.armed = true;      // the operator takes the chair home
    size_t n = g.r.sps.size();
    g.run(5000);
    CHECK_EQ(g.r.count_cmd(400), 0); CHECK_EQ(g.r.count_cmd(176), 0); CHECK_EQ(g.r.sps.size(), n);
    CHECK(g.r.armed); CHECK(g.t.drive() == Drive::ESTOP);       // still latched on our side
    CHECK(g.t.engage(g.now) == Refuse::ESTOP);
}

TEST(slew_goes_through_zero_and_keeps_its_limits) {
    Rig g; g.engaged(); g.drive(0.8f, 0, 2000); g.r.sps.clear();
    g.drive(-0.8f, 0, 3000);
    bool neg = false;
    for (size_t i = 1; i < g.r.sps.size(); ++i) {
        const float a = g.r.sps[i - 1].vx, b = g.r.sps[i].vx;
        if (a > 0) CHECK(b >= 0);                           // never across zero in one step
        if (b < 0) neg = true;
        if (a > 0 || (a == 0 && b == 0)) CHECK(a - b <= 2.5f * 0.06f + 1e-6f);     // decel
        else CHECK(a - b <= 1.0f * 0.06f + 1e-6f);          // accel in the new direction
    }
    CHECK(neg); CHECK_NEAR(check::last(g.r.sps).vx, -0.8, 1e-5);
}

TEST(a_restarted_or_wrapped_publisher_drives_on) {
    Rig g; g.engaged();
    auto feed = [&](float v, uint32_t s0, int n) {
        for (int i = 0; i < n; ++i) { CHECK(twist(g.t, v, 0, s0 + uint32_t(i), g.now) == CmdRefuse::OK); g.run(50); }
    };
    feed(0.3f, 5000000, 20);
    feed(0.6f, 1, 20);                                       // the publisher restarted: its commands are newer
    CHECK_NEAR(check::last(g.r.sps).vx, 0.6, 1e-5);
    feed(0.5f, 7, 5);                                        // just behind the last number: still newer
    feed(0.2f, 0xFFFFFFF0u, 16);
    feed(0.1f, 0, 20);                                       // wrap
    CHECK_NEAR(check::last(g.r.sps).vx, 0.1, 1e-5);
}

TEST(events_are_delivered_after_the_state_and_callbacks_may_call_back) {
    Refuse seen = Refuse::LINK; bool armed_at_event = false;
    uint64_t now = 1000; FakeRover r; Terminator* tp = nullptr;
    Terminator t({}, [&](const uint8_t* d, size_t k) { r.rx(d, k, now); },
                 [&](const Event& e) {
                     if (e.kind == Ev::ARMED) { armed_at_event = tp->state().armed; seen = tp->engage(now); }
                 });
    tp = &t;
    auto run = [&](uint64_t ms) { for (uint64_t end = now + ms; now < end; now += 10) {
        r.step(now); if (!r.out.empty()) { auto o = std::move(r.out); r.out.clear(); t.on_bytes(o.data(), o.size(), now); } t.tick(now); } };
    run(1500); CHECK(t.arm(now) == Refuse::OK); run(2500);
    CHECK(armed_at_event); CHECK(seen == Refuse::OK); CHECK(t.drive() == Drive::ACTIVE);
}

TEST(one_lost_heartbeat_is_not_a_stale_link) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 500);
    g.r.no_hb = true; g.drive(0.5f, 0, 2500);               // 2.5 s without heartbeat, telemetry flows
    CHECK(g.t.link() == Link::UP); CHECK(g.t.drive() == Drive::ACTIVE);
    g.drive(0.5f, 0, 1500);                                 // but mode and arming may not be older than 3.5 s
    CHECK(g.t.link() == Link::STALE); CHECK(g.t.drive() == Drive::IDLE);
}

TEST(stale_link_zeros_and_hold_until_down) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.silent = true; g.r.cmds.clear(); g.r.mode = GUIDED;
    size_t n = 0; g.r.ignore_cmds = true;
    g.drive(0.5f, 0, 1050); n = g.r.sps.size();             // 1 s without an ATTITUDE ends the drive, STALE comes later
    g.drive(0.5f, 0, 3000);                                 // zeros for half a second, HOLD goes on
    CHECK(g.r.sps.size() >= n + 7 && g.r.sps.size() <= n + 11); CHECK_EQ(nonzero_sps(g.r, n), 0);
    CHECK(g.r.count_cmd(176, HOLD) >= 3); CHECK_EQ(g.r.count_cmd(176, GUIDED), 0); CHECK_EQ(g.r.count_cmd(400), 0);
}

// ---- pinned behaviours --------------------------------------------------------------------------------
// What the connector does today, taken over unchanged (README.md, "Behaviours to know"). These cases say
// what IS, not what is wanted: whoever changes one of these behaviours changes its case in the same commit.

static int forced_disarms(const FakeRover& r) {
    int k = 0; for (auto& c : r.cmds) k += c.command == 400 && c.param1 == 0 && c.param2 == 21196.0f;
    return k;
}

// 1. An e-stop acts in every mode, also while the passenger drives in MANUAL.
TEST(pinned_estop_forces_disarm_and_hold_out_of_the_passengers_manual) {
    Rig g; g.r.mode = MANUAL; g.r.armed = true; g.r.rc[2] = 1800; g.up(); g.r.cmds.clear();
    g.r.ignore_cmds = true;
    g.t.estop(g.now); g.run(4000);
    CHECK_EQ(forced_disarms(g.r), 5);                       // both, after 0, 0.5, 1, 2, 3 s ... until a heartbeat shows them
    CHECK_EQ(g.r.count_cmd(176, HOLD), 5);
    CHECK_EQ(g.r.count_cmd(176), 5); CHECK_EQ(g.r.count_cmd(400), 5);
    g.r.ignore_cmds = false; g.run(2000);
    CHECK(!g.r.armed); CHECK_EQ(g.r.mode, uint32_t(HOLD)); CHECK(g.t.estop_confirmed());
    g.r.cmds.clear(); g.run(3000); CHECK_EQ(forced_disarms(g.r), 0);
}

// 2. Disarm and the three modes are accepted while the passenger drives in MANUAL: nothing asks who drives.
TEST(pinned_disarm_and_mode_requests_are_taken_while_the_passenger_drives) {
    auto manual = [](Rig& g) { g.r.mode = MANUAL; g.r.armed = true; g.r.rc[2] = 1800; g.up(); g.r.cmds.clear(); };
    {   Rig g; manual(g); CHECK(g.t.disarm(g.now) == Refuse::OK); g.run(100);
        CHECK(!g.r.armed); CHECK_EQ(g.r.count_cmd(400), 1); CHECK_EQ(forced_disarms(g.r), 0); }   // not forced
    for (uint32_t m : {uint32_t(HOLD), uint32_t(GUIDED)}) {
        Rig g; manual(g); CHECK(g.t.set_mode(m, g.now) == Refuse::OK); g.run(100);
        CHECK_EQ(g.r.mode, m); CHECK(g.t.drive() == Drive::IDLE);
    }
    {   Rig g; manual(g); g.r.mode = HOLD; g.run(1100);
        CHECK(g.t.set_mode(MANUAL, g.now) == Refuse::OK); g.run(100); CHECK_EQ(g.r.mode, uint32_t(MANUAL)); }
    // arm and engage are the ones that do ask
    {   Rig g; manual(g); CHECK(g.t.arm(g.now) == Refuse::MODE); CHECK(g.t.engage(g.now) == Refuse::MODE); }
}

// 3. Sticks moved in GUIDED: the connector asks for HOLD itself, until a heartbeat shows that GUIDED has ended. It learns the mode from the
//    1 Hz heartbeat, so a passenger who takes over with stick AND mode switch can be put back into HOLD.
TEST(pinned_stick_yield_requests_hold_and_can_undo_a_switch_to_manual) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000); g.r.cmds.clear();
    g.run(50);
    g.r.last_hb = g.now; g.r.mode = MANUAL; g.r.rc[2] = 1800;       // just after a heartbeat
    g.drive(0.5f, 0, 300);
    CHECK(g.t.drive() == Drive::YIELDED); CHECK_EQ(g.count(Ev::YIELD_STICKS), 1);
    CHECK_EQ(g.r.count_cmd(176, HOLD), 1); CHECK_EQ(g.r.mode, uint32_t(HOLD));
    {   Rig h; h.engaged(); h.drive(0.5f, 0, 1000); h.r.cmds.clear();
        h.r.ignore_cmds = true; h.r.rc[2] = 1800; h.drive(0.5f, 0, 4000);
        CHECK_EQ(h.r.count_cmd(176, HOLD), 5); CHECK_EQ(h.r.count_cmd(176), 5); }
}

// 4. A link that goes stale while driving: HOLD at once, then after 0.5 and 1 s and every second, also when DOWN,
//    until 10 s after the last heartbeat.
TEST(pinned_stale_link_hold_is_repeated_for_ten_seconds) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 1000);
    g.r.silent = true; g.r.cmds.clear(); g.r.cmd_ms.clear();
    g.drive(0.5f, 0, 7000);
    CHECK(g.t.link() == Link::DOWN);
    CHECK_EQ(g.r.count_cmd(176, HOLD), 8);                          // about 1 (no ATTITUDE), 1.5, 2, 3 ... 7 s after the last frame
    CHECK_EQ(g.r.count_cmd(176), 8); CHECK_EQ(g.r.count_cmd(400), 0);
    std::vector<uint64_t> at; for (size_t i = 0; i < g.r.cmds.size(); ++i) if (g.r.cmds[i].command == 176) at.push_back(g.r.cmd_ms[i]);
    for (size_t i = 1; i < at.size(); ++i) CHECK_EQ(at[i] - at[i - 1], uint64_t(i < 3 ? 500 : 1000));
    const size_t n = g.r.sps.size(); g.drive(0.5f, 0, 2000); CHECK_EQ(g.r.sps.size(), n);
    g.drive(0.5f, 0, 5000); const int last = g.r.count_cmd(176, HOLD); CHECK(last >= 9 && last <= 11);
    g.drive(0.5f, 0, 10000); CHECK_EQ(g.r.count_cmd(176, HOLD), last);
    // while the passenger drives (we were not driving), a stale link sends no HOLD
    Rig h; h.r.mode = MANUAL; h.r.armed = true; h.up(); h.r.cmds.clear(); h.r.silent = true; h.run(7000);
    CHECK_EQ(h.r.count_cmd(176), 0); CHECK(h.r.sps.empty());
}

// 5. Whatever happens, only heartbeats, COMMAND_LONG and velocity setpoints leave: never an RC override or a
//    manual-control message, which would imitate the passenger's own input.
TEST(pinned_no_message_imitates_the_passengers_input) {
    Rig g; g.engaged(); g.drive(0.5f, 0.2f, 1000); g.run(500); g.drive(0.5f, 0, 500);
    g.r.rc[2] = 1800; g.drive(0.5f, 0, 500); g.r.rc[2] = 1500; g.run(1200);
    g.t.release(g.now); g.t.engage(g.now); g.run(1300); g.drive(0.5f, 0, 500);
    g.r.silent = true; g.run(3000); g.r.silent = false; g.run(3000);
    g.t.set_mode(MANUAL, g.now); g.run(300); g.t.disarm(g.now); g.run(300); g.t.estop(g.now); g.run(3000);
    CHECK_EQ(g.r.foreign_ids, 0);
}

// 6. After an e-stop the whole way back is open to requests alone: release, arm, engage. No person takes part.
TEST(pinned_requests_alone_lead_from_an_estop_back_to_driving) {
    Rig g; g.engaged(); g.drive(0.5f, 0, 500);
    g.t.estop(g.now); g.run(1500);
    g.r.cmds.clear(); g.run(3000);
    CHECK(g.t.drive() == Drive::ESTOP); CHECK_EQ(g.r.count_cmd(400), 0); CHECK_EQ(g.r.count_cmd(176), 0);   // nothing by itself
    CHECK(g.t.release(g.now) == Refuse::OK);
    g.run(3000); CHECK(!g.r.armed); CHECK_EQ(g.r.count_cmd(400), 0); CHECK_EQ(g.r.count_cmd(176), 0);       // nor after the release
    CHECK(g.t.arm(g.now) == Refuse::OK); g.run(1200); CHECK(g.r.armed);
    CHECK(g.t.engage(g.now) == Refuse::OK); g.run(1300); g.drive(0.5f, 0, 1000);
    CHECK(g.t.drive() == Drive::ACTIVE); CHECK_NEAR(check::last(g.r.sps).vx, 0.5, 1e-5);
}

// 7. The latch is in this object only: a restarted connector starts in IDLE and will arm.
TEST(pinned_the_estop_latch_does_not_survive_a_restart) {
    Rig g; g.engaged(); g.t.estop(g.now); g.run(1500);
    CHECK(g.t.arm(g.now) == Refuse::ESTOP);
    Rig h; h.r.mode = g.r.mode; h.r.armed = g.r.armed; h.up();      // the same autopilot, a new connector
    CHECK(h.t.drive() == Drive::IDLE); CHECK(h.t.arm(h.now) == Refuse::OK);
}

// 8. AckermannCmd: `wheelbase` is only the scale from steer to yaw rate; at v = 0 no steer turns the chair.
TEST(pinned_ackermann_wheelbase_is_a_scale_and_cannot_turn_in_place) {
    auto yaw = [](float v, float angle, float wb) {
        Config c; c.wheelbase = wb;
        Rig g(c); g.engaged(); g.r.sps.clear();
        for (int i = 0; i < 40; ++i) { steer(g.t, v, angle, ++g.seq, g.now); g.run(50); }
        return double(-check::last(g.r.sps).yaw_rate);
    };
    CHECK_NEAR(yaw(0.5f, 0.3f, 0.6f), 2 * yaw(0.5f, 0.3f, 1.2f), 1e-5);
    CHECK_NEAR(yaw(0.0f, 1.0f, 0.6f), 0, 1e-9);
    CHECK_NEAR(yaw(0.8f, 1.2f, 0.6f), 1.0, 1e-5);                   // clamped to omega_max
}

// 9. The numbers a reader of MavReply and MavEvent sees; system.mavlink names them.
TEST(pinned_stale_data_is_refusal_eleven) { CHECK_EQ(int(Refuse::STALE_DATA), 11); CHECK_EQ(int(Refuse::CONFIG), 12);
    CHECK_EQ(int(Refuse::STOPPING), 13); CHECK_EQ(int(Refuse::TOO_SOON), 14); CHECK_EQ(int(Ev::RELEASE_NEEDED), 25);
    CHECK_EQ(int(Ev::REPLY), 21); CHECK_EQ(int(Ev::WITHDRAWN), 22); CHECK_EQ(int(Ev::CONDITION_LOST), 23); CHECK_EQ(int(Ev::CMD_REFUSED), 24);
    CHECK_EQ(int(CmdRefuse::DISABLED), 8); }

CHECK_MAIN()
