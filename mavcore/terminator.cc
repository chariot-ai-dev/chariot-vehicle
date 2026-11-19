#include "mavcore/terminator.hh"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace mavcore {

namespace {
constexpr uint16_t kCmdSetMode = 176, kCmdArm = 400, kCmdMsgInterval = 511;
constexpr float kForceMagic = 21196.0f;
constexpr uint8_t kArmedFlag = 0x80, kAutopilotInvalid = 8, kCompAutopilot = 1;
constexpr uint16_t kEkfAttitude = 1, kEkfPosHorizAbs = 16, kEkfConstPos = 128;
constexpr uint8_t kFrameBodyNed = 8;
constexpr uint16_t kMaskVelYawRate = 0x007 | 0x1C0 | 0x400;   // ignore position, acceleration, yaw
constexpr double kPi = 3.14159265358979323846;

float slew(float cur, float target, float up, float down, float dt) {
    // `up` limits a growing magnitude, `down` a shrinking one
    const bool shrinking = std::fabs(target) < std::fabs(cur) || (target * cur < 0);
    const float step = (shrinking ? down : up) * dt;
    return cur + std::clamp(target - cur, -step, step);
}
}  // namespace

const char* mode_name(uint32_t m) {
    switch (m) {
        case MANUAL: return "MANUAL"; case ACRO: return "ACRO"; case STEERING: return "STEERING";
        case HOLD: return "HOLD"; case LOITER: return "LOITER"; case AUTO: return "AUTO";
        case RTL: return "RTL"; case SMART_RTL: return "SMART_RTL"; case GUIDED: return "GUIDED";
        case INITIALISING: return "INITIALISING"; default: return "?";
    }
}
const char* to_string(Link l) {
    switch (l) { case Link::DOWN: return "DOWN"; case Link::SYNC: return "SYNC";
                 case Link::UP: return "UP"; default: return "STALE"; }
}
const char* to_string(Drive d) {
    switch (d) { case Drive::IDLE: return "IDLE"; case Drive::ENGAGING: return "ENGAGING";
                 case Drive::ACTIVE: return "ACTIVE"; case Drive::ZEROING: return "ZEROING";
                 case Drive::YIELDED: return "YIELDED"; default: return "ESTOP"; }
}
const char* to_string(Refuse r) {
    switch (r) { case Refuse::OK: return "OK"; case Refuse::LINK: return "LINK"; case Refuse::MODE: return "MODE";
                 case Refuse::NOT_ARMED: return "NOT_ARMED"; case Refuse::EKF: return "EKF";
                 case Refuse::FAILSAFE: return "FAILSAFE"; case Refuse::CMD_NOT_ZERO: return "CMD_NOT_ZERO";
                 case Refuse::STICKS: return "STICKS"; case Refuse::ESTOP: return "ESTOP"; default: return "BUSY"; }
}

Terminator::Terminator(Config cfg, SendFn send, EventFn ev)
    : cfg_(cfg), send_(std::move(send)), ev_(std::move(ev)) {}

void Terminator::emit(Ev k, uint32_t code, int32_t value, std::string text) {
    if (ev_) ev_(Event{k, code, value, std::move(text)});
}

template <class M>
void Terminator::tx(const M& m) {
    uint8_t buf[mav::kMaxFrame];
    const size_t n = mav::encode_msg(cfg_.sysid, cfg_.compid, tx_seq_++, m, buf);
    ++tx_frames_;
    if (send_) send_(buf, n);
}

bool Terminator::ekf_position_ok() const {
    return vs_.have_ekf && (vs_.ekf_flags & kEkfPosHorizAbs) && !(vs_.ekf_flags & kEkfConstPos);
}

bool Terminator::sticks_neutral() const {
    for (uint8_t ch : {cfg_.rc_steer_ch, cfg_.rc_thr_ch}) {
        if (ch == 0 || ch > vs_.rc_count || ch > 8) continue;      // no such channel: no operator input
        const uint16_t v = vs_.rc[ch - 1];
        if (v == 0 || v == 0xFFFF) continue;
        if (std::abs(int(v) - 1500) > int(cfg_.rc_deadband)) return false;
    }
    return true;
}

void Terminator::on_bytes(const uint8_t* data, size_t n, uint64_t now) {
    parser_.feed(data, n, [&](const mav::Frame& f) { handle(f, now); });
}

void Terminator::set_link(Link l, uint64_t now) {
    if (l == link_) return;
    link_ = l; link_since_ = now;
    switch (l) {
        case Link::SYNC: emit(Ev::LINK_SYNC); request_streams(); last_stream_req_ = now; break;
        case Link::UP:   emit(Ev::LINK_UP); break;
        case Link::STALE:
            emit(Ev::LINK_STALE);
            // rule 2: stop driving; zeros keep going out for a while; nothing resumes by itself
            if (drive_ == Drive::ENGAGING || drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING) {
                drive_ = Drive::IDLE; last_reason_ = Ev::LINK_STALE; zero_until_ms_ = now + 3000;
                out_v_ = out_w_ = 0; have_cmd_ = false;
                hold_on_return_ = true;
            }
            break;
        case Link::DOWN:
            emit(Ev::LINK_DOWN); pending_.clear();
            vs_.have_att = vs_.have_pos = vs_.have_ekf = false;
            break;
    }
}

void Terminator::handle(const mav::Frame& f, uint64_t now) {
    if (f.msgid == mav::Heartbeat::ID) {
        const auto hb = mav::Heartbeat::unpack(f.payload);
        // the autopilot's own heartbeat only: ArduPilot forwards the heartbeats of ground stations
        if (hb.autopilot == kAutopilotInvalid || f.compid != kCompAutopilot) return;
        if (vs_.vsysid != 0 && f.sysid != vs_.vsysid) return;
        vs_.vsysid = f.sysid; vs_.vcompid = f.compid;
        const bool armed = hb.base_mode & kArmedFlag;
        const bool first = vs_.hb_count == 0 || link_ == Link::DOWN;
        if (!first && hb.custom_mode != vs_.mode) emit(Ev::MODE, hb.custom_mode, 0, mode_name(hb.custom_mode));
        if (!first && armed != vs_.armed) emit(armed ? Ev::ARMED : Ev::DISARMED);
        vs_.mode = hb.custom_mode; vs_.armed = armed; vs_.system_status = hb.system_status;
        vs_.hb_ms = now; ++vs_.hb_count;
        if (link_ == Link::DOWN) set_link(Link::SYNC, now);
        else if (link_ == Link::STALE) set_link(Link::SYNC, now);
        if (hold_on_return_) {
            // we were driving when the autopilot went silent: leave the mode we had asked for
            hold_on_return_ = false;
            if (vs_.mode == GUIDED && drive_ == Drive::IDLE) command(kCmdSetMode, 1, HOLD, 0, 0, true);
        }
        return;
    }
    if (vs_.vsysid == 0 || f.sysid != vs_.vsysid || f.compid != vs_.vcompid) return;
    switch (f.msgid) {
        case mav::Attitude::ID: {
            const auto m = mav::Attitude::unpack(f.payload);
            vs_.have_att = true; vs_.att_boot_ms = m.time_boot_ms; vs_.att_ms = now;
            vs_.roll = m.roll; vs_.pitch = m.pitch; vs_.yaw = m.yaw;
            vs_.rollspeed = m.rollspeed; vs_.pitchspeed = m.pitchspeed; vs_.yawspeed = m.yawspeed;
            break; }
        case mav::LocalPositionNed::ID: {
            const auto m = mav::LocalPositionNed::unpack(f.payload);
            vs_.have_pos = true; vs_.pos_boot_ms = m.time_boot_ms; vs_.pos_ms = now;
            vs_.n = m.x; vs_.e = m.y; vs_.d = m.z; vs_.vn = m.vx; vs_.ve = m.vy; vs_.vd = m.vz;
            break; }
        case mav::GlobalPositionInt::ID: {
            const auto m = mav::GlobalPositionInt::unpack(f.payload);
            vs_.lat = m.lat; vs_.lon = m.lon; vs_.alt_mm = m.alt;
            break; }
        case mav::GpsRawInt::ID: {
            const auto m = mav::GpsRawInt::unpack(f.payload);
            vs_.gps_fix = m.fix_type; vs_.gps_sats = m.satellites_visible; vs_.gps_eph = m.eph;
            break; }
        case mav::EkfStatusReport::ID: {
            const auto m = mav::EkfStatusReport::unpack(f.payload);
            vs_.have_ekf = true; vs_.ekf_flags = m.flags; vs_.ekf_vel_var = m.velocity_variance;
            vs_.ekf_pos_var = m.pos_horiz_variance; vs_.ekf_compass_var = m.compass_variance;
            break; }
        case mav::SysStatus::ID: {
            const auto m = mav::SysStatus::unpack(f.payload);
            vs_.sensors_present = m.onboard_control_sensors_present;
            vs_.sensors_enabled = m.onboard_control_sensors_enabled;
            vs_.sensors_health = m.onboard_control_sensors_health;
            vs_.battery_v = m.voltage_battery * 1e-3f; vs_.battery_a = m.current_battery * 1e-2f;
            vs_.battery_pct = m.battery_remaining;
            break; }
        case mav::BatteryStatus::ID: {
            const auto m = mav::BatteryStatus::unpack(f.payload);
            if (m.id == 0) vs_.battery_pct = m.battery_remaining;
            break; }
        case mav::RcChannels::ID: {
            const auto m = mav::RcChannels::unpack(f.payload);
            vs_.rc_count = m.chancount; vs_.rc_rssi = m.rssi;
            const uint16_t ch[8] = {m.chan1_raw, m.chan2_raw, m.chan3_raw, m.chan4_raw,
                                    m.chan5_raw, m.chan6_raw, m.chan7_raw, m.chan8_raw};
            std::copy(ch, ch + 8, vs_.rc);
            break; }
        case mav::ServoOutputRaw::ID: {
            const auto m = mav::ServoOutputRaw::unpack(f.payload);
            vs_.servo[0] = m.servo1_raw; vs_.servo[1] = m.servo2_raw;
            vs_.servo[2] = m.servo3_raw; vs_.servo[3] = m.servo4_raw;
            break; }
        case mav::CommandAck::ID: {
            const auto m = mav::CommandAck::unpack(f.payload);
            if (m.result == 5) break;                                   // IN_PROGRESS
            for (auto it = pending_.begin(); it != pending_.end(); ++it)
                if (it->sent && it->command == m.command) { pending_.erase(it); break; }
            if (m.command != kCmdMsgInterval || m.result != 0) emit(Ev::ACK, m.command, m.result);
            break; }
        case mav::Statustext::ID: {
            const auto m = mav::Statustext::unpack(f.payload);
            std::string t(m.text.data(), strnlen(m.text.data(), m.text.size()));
            emit(Ev::STATUSTEXT, 0, m.severity, std::move(t));
            break; }
        default: break;
    }
}

void Terminator::command(uint16_t cmd, float p1, float p2, float p3, float p4, bool front) {
    Pending p{cmd, {p1, p2, p3, p4, 0, 0, 0}, 0, 0, false};
    if (front) pending_.push_front(p); else pending_.push_back(p);
}

void Terminator::pump_commands(uint64_t now) {
    if (pending_.empty() || link_ == Link::DOWN) return;
    Pending& p = pending_.front();
    if (p.sent && now - p.sent_ms < cfg_.ack_timeout_ms) return;
    if (p.sent && p.tries >= cfg_.ack_tries) {
        ++ack_timeouts_;
        const uint16_t c = p.command;
        pending_.pop_front();
        emit(Ev::ACK_TIMEOUT, c);
        return;
    }
    mav::CommandLong m;
    m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
    m.command = p.command; m.confirmation = p.tries;
    m.param1 = p.p[0]; m.param2 = p.p[1]; m.param3 = p.p[2]; m.param4 = p.p[3];
    p.sent = true; p.sent_ms = now; ++p.tries;
    tx(m);
}

void Terminator::request_streams() {
    const std::pair<uint32_t, float> s[] = {
        {mav::Attitude::ID, cfg_.hz_attitude}, {mav::LocalPositionNed::ID, cfg_.hz_local_pos},
        {mav::GlobalPositionInt::ID, cfg_.hz_global_pos}, {mav::GpsRawInt::ID, cfg_.hz_gps},
        {mav::EkfStatusReport::ID, cfg_.hz_ekf}, {mav::SysStatus::ID, cfg_.hz_sys},
        {mav::BatteryStatus::ID, cfg_.hz_battery}, {mav::RcChannels::ID, cfg_.hz_rc},
        {mav::ServoOutputRaw::ID, cfg_.hz_servo}};
    for (const auto& [id, hz] : s) {
        if (hz <= 0) continue;
        bool queued = false;
        for (const auto& p : pending_) queued |= p.command == kCmdMsgInterval && p.p[0] == float(id);
        if (!queued) command(kCmdMsgInterval, float(id), 1e6f / hz);
    }
}

void Terminator::send_setpoint(float v, float omega) {
    mav::SetPositionTargetLocalNed m;
    m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
    m.coordinate_frame = kFrameBodyNed; m.type_mask = kMaskVelYawRate;
    m.vx = v; m.yaw_rate = -omega;              // MAVLink yaw rate is + clockwise (NED)
    ++setpoints_;
    tx(m);
}

void Terminator::stop_driving(Drive to, Ev why, uint64_t now, bool hold) {
    drive_ = to; last_reason_ = why; out_v_ = out_w_ = 0;
    have_cmd_ = false;
    if (hold) { zero_until_ms_ = now + 1000; command(kCmdSetMode, 1, HOLD, 0, 0, true); }
    emit(why, vs_.mode, 0, mode_name(vs_.mode));
}

void Terminator::set_cmd(float v, float omega, uint32_t seq, uint64_t now) {
    if (have_cmd_ && seq <= cmd_seq_ && cmd_seq_ - seq < 100000) return;   // old or repeated
    if (!std::isfinite(v) || !std::isfinite(omega)) return;
    const float cv = std::clamp(v, -cfg_.v_max, cfg_.v_max);
    const float cw = std::clamp(omega, -cfg_.omega_max, cfg_.omega_max);
    if (cv != v || cw != omega) ++clamped_;
    cmd_v_ = cv; cmd_w_ = cw; cmd_seq_ = seq; cmd_ms_ = now; have_cmd_ = true;
}

void Terminator::set_cmd_ackermann(float v, float steer, float wheelbase, uint32_t seq, uint64_t now) {
    set_cmd(v, wheelbase > 0 ? v * std::tan(steer) / wheelbase : 0.0f, seq, now);
}

Refuse Terminator::arm(uint64_t now) {
    if (drive_ == Drive::ESTOP) return Refuse::ESTOP;
    if (link_ != Link::UP) return Refuse::LINK;
    if (vs_.mode != HOLD) return Refuse::MODE;
    if (vs_.system_status >= 5) return Refuse::FAILSAFE;             // MAV_STATE_CRITICAL and above
    if (!vs_.have_ekf || !(vs_.ekf_flags & kEkfAttitude)) return Refuse::EKF;
    if (cfg_.arm_needs_position && !ekf_position_ok()) return Refuse::EKF;
    if (have_cmd_ && now - cmd_ms_ < cfg_.cmd_fresh_ms &&
        (std::fabs(cmd_v_) > 0.01f || std::fabs(cmd_w_) > 0.01f)) return Refuse::CMD_NOT_ZERO;
    if (!sticks_neutral()) return Refuse::STICKS;
    command(kCmdArm, 1, 0, 0, 0, true);
    return Refuse::OK;
}

void Terminator::disarm(uint64_t) { command(kCmdArm, 0, 0, 0, 0, true); }

Refuse Terminator::engage(uint64_t now) {
    if (drive_ == Drive::ESTOP) return Refuse::ESTOP;
    if (link_ != Link::UP) return Refuse::LINK;
    if (!vs_.armed) return Refuse::NOT_ARMED;
    if (!ekf_position_ok()) return Refuse::EKF;
    if (!sticks_neutral()) return Refuse::STICKS;
    drive_ = Drive::ENGAGING; have_cmd_ = false; cmd_ms_ = now; out_v_ = out_w_ = 0;
    command(kCmdSetMode, 1, GUIDED, 0, 0, true);
    return Refuse::OK;
}

void Terminator::disengage(uint64_t now) {
    if (drive_ == Drive::ESTOP) return;
    drive_ = Drive::IDLE; out_v_ = out_w_ = 0; have_cmd_ = false;
    zero_until_ms_ = now + 1000;
    command(kCmdSetMode, 1, HOLD, 0, 0, true);
}

void Terminator::estop(uint64_t now) {
    if (drive_ != Drive::ESTOP) emit(Ev::ESTOP);
    drive_ = Drive::ESTOP; last_reason_ = Ev::ESTOP; out_v_ = out_w_ = 0; have_cmd_ = false;
    pending_.clear();
    estop_retry_ms_ = 0;
    tick(now);
}

void Terminator::release(uint64_t) {
    if (drive_ == Drive::ESTOP || drive_ == Drive::YIELDED) { drive_ = Drive::IDLE; emit(Ev::RELEASED); }
}

Refuse Terminator::set_mode(uint32_t mode, uint64_t) {
    if (mode != HOLD && mode != GUIDED && mode != MANUAL) return Refuse::MODE;
    if (drive_ == Drive::ESTOP && mode != HOLD) return Refuse::ESTOP;
    if (link_ != Link::UP) return Refuse::LINK;
    command(kCmdSetMode, 1, float(mode), 0, 0, true);
    return Refuse::OK;
}

void Terminator::tick(uint64_t now) {
    // --- the link (rule 2)
    if (link_ != Link::DOWN) {
        const uint64_t age = now - vs_.hb_ms;
        if (link_ != Link::STALE && age > cfg_.stale_ms) set_link(Link::STALE, now);
        if (link_ == Link::STALE && age > cfg_.down_ms) set_link(Link::DOWN, now);
    }
    if (link_ == Link::SYNC && (vs_.have_att && vs_.att_ms >= link_since_ ? true : now - link_since_ > 2000))
        set_link(Link::UP, now);
    if (link_ == Link::UP && cfg_.hz_attitude > 0 && now - last_stream_req_ > 3000 &&
        (!vs_.have_att || now - vs_.att_ms > 2000)) {
        request_streams(); last_stream_req_ = now;        // an autopilot reboot forgets the intervals
    }
    if (last_hb_tx_ == 0 || now - last_hb_tx_ >= cfg_.hb_period_ms) {
        mav::Heartbeat hb;
        hb.type = 18; hb.autopilot = kAutopilotInvalid; hb.system_status = 4; hb.mavlink_version = 3;
        tx(hb); last_hb_tx_ = now;
    }

    // --- the drive state (rules 1, 4, 6)
    if (drive_ == Drive::ENGAGING) {
        if (vs_.mode == GUIDED) { drive_ = Drive::ACTIVE; cmd_ms_ = now; emit(Ev::ENGAGED); }
        else if (now - cmd_ms_ > 3000) stop_driving(Drive::IDLE, Ev::CMD_HOLD, now, false);
    }
    if (drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING) {
        if (!vs_.armed) stop_driving(Drive::YIELDED, Ev::YIELD_DISARMED, now, false);
        else if (vs_.mode != GUIDED) stop_driving(Drive::YIELDED, Ev::YIELD_MODE, now, false);
        else if (!sticks_neutral()) stop_driving(Drive::YIELDED, Ev::YIELD_STICKS, now, true);
        else {
            const uint64_t age = now - cmd_ms_;      // cmd_ms_ = the engage time until a command arrives
            if (age > cfg_.cmd_hold_ms) stop_driving(Drive::IDLE, Ev::CMD_HOLD, now, true);
            else if (!have_cmd_ || age > cfg_.cmd_fresh_ms) {
                if (drive_ == Drive::ACTIVE && have_cmd_) emit(Ev::CMD_STALE);
                if (have_cmd_) drive_ = Drive::ZEROING;
            } else drive_ = Drive::ACTIVE;
        }
    }
    if (drive_ == Drive::ESTOP && link_ != Link::DOWN && now - estop_retry_ms_ >= 500 &&
        (estop_retry_ms_ == 0 || vs_.armed || vs_.mode != HOLD)) {
        estop_retry_ms_ = now;
        // both at once, outside the acknowledged queue: the disarm never waits for the mode's answer
        pending_.clear();
        for (const auto& [c, p1, p2] : {std::tuple<uint16_t, float, float>{kCmdArm, 0.0f, kForceMagic},
                                        {kCmdSetMode, 1.0f, float(HOLD)}}) {
            mav::CommandLong m;
            m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
            m.command = c; m.param1 = p1; m.param2 = p2;
            tx(m);
        }
    }
    pump_commands(now);

    // --- the setpoint stream
    if (link_ != Link::DOWN && now - last_sp_tx_ >= cfg_.setpoint_period_ms) {
        const float dt = last_sp_tx_ ? std::min<uint64_t>(now - last_sp_tx_, 200) * 1e-3f : 0.0f;
        last_sp_tx_ = now;
        if (drive_ == Drive::ACTIVE && have_cmd_) {
            out_v_ = slew(out_v_, cmd_v_, cfg_.accel_max, cfg_.decel_max, dt);
            out_w_ = slew(out_w_, cmd_w_, cfg_.alpha_max, cfg_.alpha_max, dt);
            send_setpoint(out_v_, out_w_);
        } else if (drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING) {
            out_v_ = slew(out_v_, 0, cfg_.accel_max, cfg_.decel_max, dt);
            out_w_ = slew(out_w_, 0, cfg_.alpha_max, cfg_.alpha_max, dt);
            send_setpoint(out_v_, out_w_);
        } else if (drive_ == Drive::ESTOP || now < zero_until_ms_) {
            send_setpoint(0, 0);
        }
    }
}

Health Terminator::health(uint64_t now) const {
    Health h;
    h.link = link_; h.drive = drive_; h.hb_age_ms = vs_.hb_count ? now - vs_.hb_ms : 0;
    h.rx = parser_.stats(); h.tx_frames = tx_frames_; h.setpoints = setpoints_;
    h.clamped = clamped_; h.ack_timeouts = ack_timeouts_; h.last_reason = last_reason_;
    return h;
}

Ego Terminator::ego(uint64_t now) const {
    Ego g;
    g.valid = link_ == Link::UP && vs_.have_pos && vs_.have_att && now - vs_.pos_ms < 500 &&
              now - vs_.att_ms < 500 && ekf_position_ok();
    g.x = vs_.e; g.y = vs_.n; g.z = -vs_.d;
    g.heading = std::remainder(kPi / 2 - double(vs_.yaw), 2 * kPi);
    g.speed = vs_.vn * std::cos(vs_.yaw) + vs_.ve * std::sin(vs_.yaw);
    g.yaw_rate = -vs_.yawspeed;
    g.boot_ms = vs_.pos_boot_ms;
    return g;
}

}  // namespace mavcore
