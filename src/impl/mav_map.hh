// mav_map.hh: from the terminator's view of the vehicle to the messages of chariot-contracts. No I/O.
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <limits>

#include "lib/MavCtrl.hh"
#include "mavcore/terminator.hh"

namespace ara::vehicle {

template <size_t N> void put(char (&dst)[N], const char* src) { std::snprintf(dst, N, "%s", src ? src : ""); }
inline uint32_t u32(uint64_t v) { return uint32_t(std::min<uint64_t>(v, 0xFFFFFFFFu)); }

inline EgoState ego_message(const mavcore::Ego& e, uint32_t tick, uint64_t wall_ns) {
    EgoState g{};
    g.run = 0; g.tick = tick; g.frame = e.boot_ms;
    g.sim_ns = uint64_t(e.boot_ms) * 1000000ull;         // the autopilot's clock (time since its boot)
    g.x = e.x; g.y = e.y; g.z = e.z; g.heading = e.heading;
    g.speed = e.speed; g.yaw_rate = e.yaw_rate;
    g.wall_ns = wall_ns;
    return g;                                            // accel, steer, throttle, brake: not measured, 0
}

// What there is no report of is unknown in the message, too: NaN, mode 0xFFFFFFFF, no bit in `samples`.
inline MavState state_message(const mavcore::Terminator& t, uint64_t now) {
    const auto& vs = t.state();
    MavState m{};
    auto sample = [&](bool have, uint64_t ms, uint32_t bit, uint32_t& age) {
        if (!have) return;
        m.samples |= bit; age = u32(now > ms ? now - ms : 0);
    };
    sample(vs.have_hb, vs.hb_ms, 1, m.heartbeat_age_ms);
    sample(vs.have_att, vs.att_ms, 2, m.attitude_age_ms);
    sample(vs.have_gpos, vs.gpos_ms, 4, m.position_age_ms);
    sample(vs.have_gps, vs.gps_ms, 8, m.gps_age_ms);
    sample(vs.have_ekf, vs.ekf_ms, 16, m.ekf_age_ms);
    sample(vs.have_sys, vs.sys_ms, 32, m.sys_age_ms);
    sample(vs.have_rc, vs.rc_ms, 64, m.rc_age_ms);
    sample(vs.have_servo, vs.servo_ms, 128, m.servo_age_ms);
    m.ts_ms = now; m.boot_ms = vs.att_boot_ms;
    m.link = static_cast<decltype(m.link)>(static_cast<int>(t.link()));
    m.mode = vs.have_hb ? vs.mode : 0xFFFFFFFFu;
    put(m.mode_name, vs.have_hb ? mavcore::mode_name(vs.mode) : "UNKNOWN");
    m.armed = vs.armed; m.system_status = vs.system_status;
    m.ekf_flags = vs.ekf_flags; m.ekf_position_ok = t.ekf_position_ok();
    m.ekf_vel_var = vs.ekf_vel_var; m.ekf_pos_var = vs.ekf_pos_var;
    m.roll = vs.roll; m.pitch = vs.pitch; m.yaw = vs.yaw;
    m.rollspeed = vs.rollspeed; m.pitchspeed = vs.pitchspeed; m.yawspeed = vs.yawspeed;
    m.lat = vs.lat; m.lon = vs.lon; m.alt = vs.alt;
    m.gps_fix = vs.gps_fix; m.gps_sats = vs.gps_sats;
    m.gps_hdop = vs.gps_eph == 0xFFFF ? mavcore::kUnknown : vs.gps_eph * 0.01f;
    m.battery_v = vs.battery_v; m.battery_a = vs.battery_a; m.battery_pct = vs.battery_pct;
    m.sensors_present = vs.sensors_present; m.sensors_enabled = vs.sensors_enabled;
    m.sensors_health = vs.sensors_health;
    m.rc_channels = vs.rc_count; m.rc_rssi = vs.rc_rssi;
    m.rc_count = 8; std::copy(vs.rc, vs.rc + 8, m.rc);
    m.servo_count = 4; std::copy(vs.servo, vs.servo + 4, m.servo);
    m.sticks_neutral = vs.have_rc && t.sticks_neutral();
    m.parking_brake = static_cast<decltype(m.parking_brake)>(static_cast<int>(vs.brake));
    return m;
}

inline MavHealth health_message(const mavcore::Health& h, const mavcore::Transport& tr, uint64_t rx_overflow,
                                uint64_t reopens, uint64_t now) {
    MavHealth m{};
    m.ts_ms = now;
    m.link = static_cast<decltype(m.link)>(static_cast<int>(h.link));
    m.drive = static_cast<decltype(m.drive)>(static_cast<int>(h.drive));
    m.transport_open = tr.is_open();
    m.hb_age_ms = u32(h.hb_age_ms);
    m.rx_frames = h.rx.frames; m.rx_crc_errors = h.rx.crc_errors; m.rx_seq_gaps = h.rx.seq_gaps;
    m.rx_unknown = h.rx.unknown; m.rx_dropped_bytes = h.rx.dropped_bytes + rx_overflow;
    m.tx_frames = h.tx_frames; m.tx_dropped_frames = tr.refused(); m.tx_withdrawn = h.withdrawn;
    m.setpoints = h.setpoints; m.clamped = h.clamped;
    m.ack_timeouts = h.ack_timeouts; m.reopens = reopens;
    m.last_reason = static_cast<uint32_t>(h.last_reason);
    put(m.last_reason_name, mavcore::to_string(h.last_reason));
    m.cmds_refused = h.cmds_refused;
    m.last_cmd_refuse = static_cast<decltype(m.last_cmd_refuse)>(static_cast<int>(h.last_cmd_refuse));
    put(m.config_error, h.config_error.c_str());
    m.stops = h.stops; m.stop_tries = h.stop_tries; m.stop_age_ms = u32(h.stop_age_ms);
    return m;
}

inline MavEvent event_message(const mavcore::Event& e, uint64_t now) {
    MavEvent m{};
    m.ts_ms = now;
    m.kind = static_cast<decltype(m.kind)>(static_cast<int>(e.kind));
    put(m.name, mavcore::to_string(e.kind));
    m.code = e.code; m.value = e.value;
    put(m.text, e.text.c_str());
    return m;
}

inline MavReply reply_message(mavcore::Refuse why, const mavcore::Terminator& t) {
    MavReply r{};
    r.refuse = static_cast<decltype(r.refuse)>(static_cast<int>(why));
    put(r.reason, mavcore::to_string(why));
    r.link = static_cast<decltype(r.link)>(static_cast<int>(t.link()));
    r.drive = static_cast<decltype(r.drive)>(static_cast<int>(t.drive()));
    r.mode = t.state().have_hb ? t.state().mode : 0xFFFFFFFFu;
    r.armed = t.state().armed; r.ekf_position_ok = t.ekf_position_ok();
    return r;
}

}  // namespace ara::vehicle
