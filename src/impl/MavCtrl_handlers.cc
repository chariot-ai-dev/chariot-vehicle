// MavCtrl: the MAVLink terminator as a Theia node. The rules are mavcore::Terminator's (unit-tested
// without Theia, and against ArduRover SITL); this file maps them to the ports of system/vehicle/package.art.
#include "lib/MavCtrl.hh"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "impl/mav_hub.hh"

namespace ara::vehicle {

namespace {

constexpr uint32_t kTickMs = 10;

uint64_t now_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
uint64_t wall_ns() {
    timespec ts{}; clock_gettime(CLOCK_REALTIME, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}
template <size_t N> void put(char (&dst)[N], const char* src) {
    std::snprintf(dst, N, "%s", src ? src : "");
}
const char* ev_name(mavcore::Ev k) { return mavcore::to_string(k); }

void fill_reply(MavReply& r, mavcore::Refuse why, const mavcore::Terminator& t) {
    r.refuse = static_cast<decltype(r.refuse)>(static_cast<int>(why));
    put(r.reason, mavcore::to_string(why));
    r.link = static_cast<decltype(r.link)>(static_cast<int>(t.link()));
    r.drive = static_cast<decltype(r.drive)>(static_cast<int>(t.drive()));
    r.mode = t.state().mode; r.armed = t.state().armed; r.ekf_position_ok = t.ekf_position_ok();
}

}  // namespace

void MavCtrl::init(MavCtrlState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    mavcore::Config c;
    c.sysid = static_cast<uint8_t>(cfg.u32("sysid", c.sysid));
    c.compid = static_cast<uint8_t>(cfg.u32("compid", c.compid));
    c.v_max = static_cast<float>(cfg.f64("v_max", c.v_max));
    c.omega_max = static_cast<float>(cfg.f64("omega_max", c.omega_max));
    c.accel_max = static_cast<float>(cfg.f64("accel_max", c.accel_max));
    c.decel_max = static_cast<float>(cfg.f64("decel_max", c.decel_max));
    c.alpha_max = static_cast<float>(cfg.f64("alpha_max", c.alpha_max));
    c.cmd_fresh_ms = cfg.u32("cmd_fresh_ms", c.cmd_fresh_ms);
    c.cmd_hold_ms = cfg.u32("cmd_hold_ms", c.cmd_hold_ms);
    c.stale_ms = cfg.u32("stale_ms", c.stale_ms);
    c.down_ms = cfg.u32("down_ms", c.down_ms);
    c.rc_steer_ch = static_cast<uint8_t>(cfg.u32("rc_steer_ch", c.rc_steer_ch));
    c.rc_thr_ch = static_cast<uint8_t>(cfg.u32("rc_thr_ch", c.rc_thr_ch));
    c.rc_deadband = static_cast<uint16_t>(cfg.u32("rc_deadband", c.rc_deadband));
    c.arm_needs_position = cfg.boolean("arm_needs_position", c.arm_needs_position);
    c.hz_attitude = static_cast<float>(cfg.f64("hz_attitude", c.hz_attitude));
    c.hz_local_pos = static_cast<float>(cfg.f64("hz_local_pos", c.hz_local_pos));
    s.wheelbase = static_cast<float>(cfg.f64("wheelbase", s.wheelbase));
    s.accept_ackermann = cfg.boolean("accept_ackermann", s.accept_ackermann);
    const double hz = cfg.f64("state_hz", 10.0);
    s.state_period_ms = hz > 0 ? static_cast<uint32_t>(1000.0 / hz) : 100;

    s.term = std::make_unique<mavcore::Terminator>(
        c,
        [](const uint8_t* d, size_t n) { MavHub::instance().transport.write(d, n); },
        [this](const mavcore::Event& e) {
            MavEvent m{};
            m.ts_ms = now_ms();
            m.kind = static_cast<decltype(m.kind)>(static_cast<int>(e.kind));
            put(m.name, ev_name(e.kind));
            m.code = e.code; m.value = e.value;
            put(m.text, e.text.c_str());
            broadcast_event_out_event(m);
            if (e.kind != mavcore::Ev::ACK)
                std::fprintf(stderr, "[%s] %s code=%u value=%d %s\n", kNodeName, m.name, e.code, e.value, m.text);
        });

    pg_join<MavDriveCmd>();
    pg_join<AckermannCmd>();
    pg_join<MavRequestCast>();
    {
        auto& hub = MavHub::instance();
        std::lock_guard<std::mutex> l(hub.mu);
        hub.emitter = this;
    }
    std::fprintf(stderr, "[%s] up: sysid %u compid %u v_max %.2f omega_max %.2f\n", kNodeName,
                 unsigned(c.sysid), unsigned(c.compid), double(c.v_max), double(c.omega_max));
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void MavCtrl::handle_info(const char* info, MavCtrlState& s) {
    if (!info || !s.term) return;
    auto& hub = MavHub::instance();
    const bool tick = std::strcmp(info, "tick") == 0;
    if (!tick && std::strcmp(info, "rx") != 0) return;

    // the received bytes, whichever message woke us
    std::vector<uint8_t> rx;
    { std::lock_guard<std::mutex> l(hub.mu); rx.swap(hub.rx); }
    const uint64_t now = now_ms();
    if (!rx.empty()) s.term->on_bytes(rx.data(), rx.size(), now);
    if (!tick) return;

    auto& t = *s.term;
    t.tick(now);
    hub.transport.flush();                    // what the kernel did not take last time (whole frames only)
    const auto& vs = t.state();

    // EgoState: one per new position sample, only while the EKF has a position
    const mavcore::Ego e = t.ego(now);
    if (e.valid && (!s.have_last_pos || e.boot_ms != s.last_pos_boot_ms)) {
        s.have_last_pos = true; s.last_pos_boot_ms = e.boot_ms;
        EgoState g{};
        g.run = 0; g.tick = s.ego_tick++; g.frame = e.boot_ms;
        g.sim_ns = uint64_t(e.boot_ms) * 1000000ull;     // the autopilot's clock (time since its boot)
        g.x = e.x; g.y = e.y; g.z = e.z; g.heading = e.heading;
        g.speed = e.speed; g.accel = 0; g.steer = 0; g.throttle = 0; g.brake = 0;
        g.wall_ns = wall_ns();
        broadcast_ego_out_state(g);
    }

    if (now - s.last_state_ms >= s.state_period_ms) {
        s.last_state_ms = now;
        MavState m{};
        m.ts_ms = now; m.boot_ms = vs.att_boot_ms;
        m.link = static_cast<decltype(m.link)>(static_cast<int>(t.link()));
        m.mode = vs.mode; put(m.mode_name, mavcore::mode_name(vs.mode));
        m.armed = vs.armed; m.system_status = vs.system_status;
        m.ekf_flags = vs.ekf_flags; m.ekf_position_ok = t.ekf_position_ok();
        m.ekf_vel_var = vs.ekf_vel_var; m.ekf_pos_var = vs.ekf_pos_var;
        m.roll = vs.roll; m.pitch = vs.pitch; m.yaw = vs.yaw;
        m.rollspeed = vs.rollspeed; m.pitchspeed = vs.pitchspeed; m.yawspeed = vs.yawspeed;
        m.lat = vs.lat * 1e-7; m.lon = vs.lon * 1e-7; m.alt = vs.alt_mm * 1e-3f;
        m.gps_fix = vs.gps_fix; m.gps_sats = vs.gps_sats;
        m.gps_hdop = vs.gps_eph == 0xFFFF ? -1.0f : vs.gps_eph * 0.01f;
        m.battery_v = vs.battery_v; m.battery_a = vs.battery_a; m.battery_pct = vs.battery_pct;
        m.sensors_present = vs.sensors_present; m.sensors_enabled = vs.sensors_enabled;
        m.sensors_health = vs.sensors_health;
        m.rc_channels = vs.rc_count; m.rc_rssi = vs.rc_rssi;
        m.rc_count = 8; for (int i = 0; i < 8; ++i) m.rc[i] = vs.rc[i];
        m.servo_count = 4; for (int i = 0; i < 4; ++i) m.servo[i] = vs.servo[i];
        m.sticks_neutral = t.sticks_neutral();
        broadcast_state_out_state(m);
    }

    const int link = static_cast<int>(t.link()), drive = static_cast<int>(t.drive());
    if (now - s.last_health_ms >= 500 || link != s.last_link || drive != s.last_drive) {
        s.last_health_ms = now; s.last_link = link; s.last_drive = drive;
        const mavcore::Health h = t.health(now);
        MavHealth m{};
        m.ts_ms = now;
        m.link = static_cast<decltype(m.link)>(link);
        m.drive = static_cast<decltype(m.drive)>(drive);
        m.transport_open = hub.transport.is_open();
        m.hb_age_ms = static_cast<uint32_t>(h.hb_age_ms > 0xFFFFFFFFull ? 0xFFFFFFFFull : h.hb_age_ms);
        m.rx_frames = h.rx.frames; m.rx_crc_errors = h.rx.crc_errors; m.rx_seq_gaps = h.rx.seq_gaps;
        m.rx_unknown = h.rx.unknown; m.rx_dropped_bytes = h.rx.dropped_bytes + hub.rx_overflow.load();
        m.tx_dropped_frames = hub.transport.drops();
        m.tx_frames = h.tx_frames; m.setpoints = h.setpoints; m.clamped = h.clamped;
        m.ack_timeouts = h.ack_timeouts; m.reopens = hub.reopens.load();
        m.last_reason = static_cast<uint32_t>(h.last_reason);
        put(m.last_reason_name, ev_name(h.last_reason));
        broadcast_health_out_health(m);
    }

    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void MavCtrl::handle_cast(const MavDriveCmd& msg, MavCtrlState& s) {
    if (s.term) s.term->set_cmd(msg.v, msg.omega, msg.seq, now_ms());
}

void MavCtrl::handle_cast(const AckermannCmd& msg, MavCtrlState& s) {
    if (!s.term || !s.accept_ackermann) return;
    if (msg.path != 0) return;            // 1 = raw throttle / brake: a CARLA path, not a chair command
    s.term->set_cmd_ackermann(msg.speed, msg.steer, s.wheelbase, ++s.ack_seq, now_ms());
}

namespace {
mavcore::Refuse apply(mavcore::Terminator& t, int kind, uint32_t mode) {
    const uint64_t now = now_ms();
    switch (kind) {
        case 0: return mavcore::Refuse::OK;                      // STATUS
        case 1: return t.set_mode(mode, now);                    // SET_MODE
        case 2: return t.arm(now);                               // ARM
        case 3: return t.disarm(now);                            // DISARM
        case 4: return t.engage(now);                            // ENGAGE
        case 5: t.disengage(now); return mavcore::Refuse::OK;    // DISENGAGE
        case 6: t.estop(now); return mavcore::Refuse::OK;        // ESTOP
        case 7: return t.release(now);                           // RELEASE
        default: return mavcore::Refuse::UNKNOWN_REQUEST;
    }
}
}  // namespace

void MavCtrl::handle_cast(const MavRequestCast& req, MavCtrlState& s) {
    if (!s.term) return;
    const mavcore::Refuse why = apply(*s.term, static_cast<int>(req.kind), req.mode);
    MavEvent m{};
    m.ts_ms = now_ms();
    m.kind = static_cast<decltype(m.kind)>(21);                  // MAV_EV_REPLY
    put(m.name, mavcore::to_string(why));
    m.code = static_cast<uint32_t>(req.kind); m.value = static_cast<int32_t>(why);
    put(m.text, req.source);
    broadcast_event_out_event(m);
    if (static_cast<int>(req.kind) != 0)
        std::fprintf(stderr, "[%s] request %d mode %u from '%s' (feed) -> %s\n", kNodeName,
                     static_cast<int>(req.kind), req.mode, req.source, m.name);
}

MavReply MavCtrl::handle_call(const MavRequest& req, MavCtrlState& s) {
    MavReply r{};
    if (!s.term) { r.refuse = static_cast<decltype(r.refuse)>(1); put(r.reason, "LINK"); return r; }
    auto& t = *s.term;
    const mavcore::Refuse why = apply(t, static_cast<int>(req.kind), req.mode);
    fill_reply(r, why, t);
    if (static_cast<int>(req.kind) != 0)
        std::fprintf(stderr, "[%s] request %d mode %u from '%s' -> %s\n", kNodeName, static_cast<int>(req.kind),
                     req.mode, req.source, r.reason);
    return r;
}

}  // namespace ara::vehicle
