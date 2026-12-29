#include "mavcore/terminator.hh"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace mavcore {

namespace {
constexpr uint16_t kCmdSetMode = 176, kCmdArm = 400, kCmdMsgInterval = 511;
constexpr float kForceMagic = 21196.0f;
constexpr uint8_t kArmedFlag = 0x80, kAutopilotInvalid = 8, kCompAutopilot = 1;
constexpr uint8_t kTypeGroundRover = 10, kTypeSurfaceBoat = 11;      // what ArduRover reports
constexpr uint16_t kEkfAttitude = 1, kEkfPosHorizAbs = 16, kEkfConstPos = 128;
constexpr uint8_t kFrameBodyNed = 8;
constexpr uint16_t kMaskVelYawRate = 0x007 | 0x1C0 | 0x400;   // ignore position, acceleration, yaw
constexpr double kPi = 3.14159265358979323846;

// `up` limits a growing magnitude, `down` a shrinking one. A change of sign goes through zero: the
// output first comes to rest at `down`, and only the next step starts in the new direction.
float slew(float cur, float target, float up, float down, float dt) {
    if (cur != 0 && target * cur <= 0) {
        const float step = down * dt;
        return std::fabs(cur) <= step ? 0.0f : cur - std::copysign(step, cur);
    }
    const bool shrinking = std::fabs(target) < std::fabs(cur);
    const float step = (shrinking ? down : up) * dt;
    return cur + std::clamp(target - cur, -step, step);
}
bool driving(Drive d) { return d == Drive::ENGAGING || d == Drive::ACTIVE || d == Drive::ZEROING; }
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
                 case Refuse::STICKS: return "STICKS"; case Refuse::ESTOP: return "ESTOP";
                 case Refuse::BUSY: return "BUSY"; case Refuse::UNKNOWN_REQUEST: return "UNKNOWN_REQUEST";
                 default: return "STALE_DATA"; }
}
const char* to_string(Ev k) {
    switch (k) {
        case Ev::LINK_SYNC: return "LINK_SYNC"; case Ev::LINK_UP: return "LINK_UP";
        case Ev::LINK_STALE: return "LINK_STALE"; case Ev::LINK_DOWN: return "LINK_DOWN";
        case Ev::MODE: return "MODE"; case Ev::ARMED: return "ARMED"; case Ev::DISARMED: return "DISARMED";
        case Ev::ENGAGED: return "ENGAGED"; case Ev::CMD_STALE: return "CMD_STALE";
        case Ev::CMD_HOLD: return "CMD_HOLD"; case Ev::YIELD_MODE: return "YIELD_MODE";
        case Ev::YIELD_DISARMED: return "YIELD_DISARMED"; case Ev::YIELD_STICKS: return "YIELD_STICKS";
        case Ev::ESTOP: return "ESTOP"; case Ev::RELEASED: return "RELEASED"; case Ev::ACK: return "ACK";
        case Ev::ACK_TIMEOUT: return "ACK_TIMEOUT"; case Ev::STATUSTEXT: return "STATUSTEXT";
        case Ev::CLAMPED: return "CLAMPED"; case Ev::DATA_STALE: return "DATA_STALE";
        default: return "ENGAGE_FAILED";
    }
}

Terminator::Terminator(Config cfg, SendFn send, EventFn ev)
    : cfg_(cfg), send_(std::move(send)), ev_(std::move(ev)) {
    const std::pair<uint32_t, float> s[] = {
        {mav::Attitude::ID, cfg_.hz_attitude}, {mav::LocalPositionNed::ID, cfg_.hz_local_pos},
        {mav::GlobalPositionInt::ID, cfg_.hz_global_pos}, {mav::GpsRawInt::ID, cfg_.hz_gps},
        {mav::EkfStatusReport::ID, cfg_.hz_ekf}, {mav::SysStatus::ID, cfg_.hz_sys},
        {mav::BatteryStatus::ID, cfg_.hz_battery}, {mav::RcChannels::ID, cfg_.hz_rc},
        {mav::ServoOutputRaw::ID, cfg_.hz_servo}};
    for (const auto& [id, hz] : s) if (hz > 0) streams_.push_back({id, hz, 0, 0, false, false, 0});
}

// ---- entry bookkeeping: the monotone clock and the deferred events -------------------------------
void Terminator::enter(uint64_t now) {
    if (now > now_) now_ = now;
    ++depth_;
}
void Terminator::leave() {
    if (--depth_ > 0) return;
    while (!evq_.empty()) {
        std::vector<Event> q; q.swap(evq_);
        if (ev_) for (const auto& e : q) ev_(e);       // a callback may call back in: it flushes its own
    }
}
void Terminator::emit(Ev k, uint32_t code, int32_t value, std::string text) {
    evq_.push_back(Event{k, code, value, std::move(text)});
}

template <class M>
void Terminator::tx(const M& m) {
    uint8_t buf[mav::kMaxFrame];
    const size_t n = mav::encode_msg(cfg_.sysid, cfg_.compid, tx_seq_++, m, buf);
    ++tx_frames_;
    if (send_) send_(buf, n);
}

Terminator::Stream* Terminator::stream(uint32_t id) {
    for (auto& s : streams_) if (s.id == id) return &s;
    return nullptr;
}

bool Terminator::rc_fresh() const {
    return cfg_.hz_rc <= 0 || (vs_.have_rc && age(vs_.rc_ms) <= cfg_.data_stale_ms);
}

bool Terminator::ekf_position_ok() const {
    if (!vs_.have_ekf) return false;
    if (cfg_.hz_ekf > 0 && age(vs_.ekf_ms) > cfg_.data_stale_ms) return false;
    return (vs_.ekf_flags & kEkfPosHorizAbs) && !(vs_.ekf_flags & kEkfConstPos);
}

bool Terminator::sticks_neutral() const {
    if (!rc_fresh()) return false;                  // unknown is not neutral
    for (uint8_t ch : {cfg_.rc_steer_ch, cfg_.rc_thr_ch}) {
        if (ch == 0 || ch > vs_.rc_count || ch > 8) continue;      // no such channel: no operator input
        const uint16_t v = vs_.rc[ch - 1];
        if (v == 0 || v == 0xFFFF) continue;
        if (std::abs(int(v) - 1500) > int(cfg_.rc_deadband)) return false;
    }
    return true;
}

void Terminator::on_bytes(const uint8_t* data, size_t n, uint64_t now) {
    enter(now);
    if (in_feed_) {
        rx_defer_.insert(rx_defer_.end(), data, data + n);        // fed from inside the parser's callback
    } else {
        in_feed_ = true;
        parser_.feed(data, n, [&](const mav::Frame& f) { handle(f); });
        while (!rx_defer_.empty()) {
            std::vector<uint8_t> d; d.swap(rx_defer_);
            parser_.feed(d.data(), d.size(), [&](const mav::Frame& f) { handle(f); });
        }
        in_feed_ = false;
    }
    leave();
}

void Terminator::set_link(Link l) {
    if (l == link_) return;
    link_ = l; link_since_ = now_;
    switch (l) {
        case Link::SYNC: emit(Ev::LINK_SYNC); request_streams(true); break;
        case Link::UP:   emit(Ev::LINK_UP); break;
        case Link::STALE:
            emit(Ev::LINK_STALE);
            purge_drive_requests();
            // rule 2: stop driving; zeros and HOLD keep going out until DOWN; nothing resumes by itself
            if (driving(drive_)) {
                drive_ = Drive::IDLE; last_reason_ = Ev::LINK_STALE;
                out_v_ = out_w_ = 0; have_cmd_ = false; guided_acked_ = false;
                zero_while_stale_ = true; hold_on_return_ = true; stale_hold_ms_ = now_;
                mav::CommandLong m;
                m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
                m.command = kCmdSetMode; m.param1 = 1; m.param2 = float(HOLD);
                tx(m);                               // the autopilot may still hear us
            }
            break;
        case Link::DOWN:
            emit(Ev::LINK_DOWN);
            slots_.clear();
            vs_.have_att = vs_.have_pos = vs_.have_ekf = vs_.have_rc = false;
            zero_while_stale_ = false;
            for (auto& s : streams_) { s.seen = false; s.requested = false; s.asks = 0; }
            break;
    }
}

void Terminator::handle(const mav::Frame& f) {
    if (f.msgid == mav::Heartbeat::ID) {
        const auto hb = mav::Heartbeat::unpack(f.payload);
        // only OUR autopilot: ArduPilot forwards the heartbeats of ground stations and of other vehicles
        if (f.sysid != cfg_.vehicle_sysid || f.compid != kCompAutopilot) return;
        if (hb.autopilot == kAutopilotInvalid) return;
        if (hb.type != kTypeGroundRover && hb.type != kTypeSurfaceBoat) return;
        const bool armed = hb.base_mode & kArmedFlag;
        const bool known = vs_.hb_count > 0 && link_ != Link::DOWN;
        const bool mode_changed = known && hb.custom_mode != vs_.mode;
        const bool armed_changed = known && armed != vs_.armed;
        vs_.vsysid = f.sysid; vs_.vcompid = f.compid;
        vs_.mode = hb.custom_mode; vs_.armed = armed; vs_.system_status = hb.system_status;
        vs_.hb_ms = vs_.rx_ms = now_; ++vs_.hb_count;
        if (mode_changed) emit(Ev::MODE, vs_.mode, 0, mode_name(vs_.mode));
        if (armed_changed) emit(armed ? Ev::ARMED : Ev::DISARMED);
        if (link_ == Link::DOWN || link_ == Link::STALE) set_link(Link::SYNC);
        if (hold_on_return_) {
            // we were driving when the autopilot went silent: leave the mode we had asked for
            hold_on_return_ = false; zero_while_stale_ = false;
            if (vs_.mode == GUIDED && drive_ == Drive::IDLE) request(kCmdSetMode, 1, float(HOLD), cfg_.ack_tries);
        }
        if (drive_ == Drive::ESTOP && estop_tx_done_ && !vs_.armed && vs_.mode == HOLD) estop_confirmed_ = true;
        return;
    }
    if (vs_.vsysid == 0 || f.sysid != vs_.vsysid || f.compid != vs_.vcompid) return;
    vs_.rx_ms = now_;
    if (Stream* s = stream(f.msgid)) { s->rx_ms = now_; s->seen = true; s->asks = 0; }
    switch (f.msgid) {
        case mav::Attitude::ID: {
            const auto m = mav::Attitude::unpack(f.payload);
            vs_.have_att = true; vs_.att_boot_ms = m.time_boot_ms; vs_.att_ms = now_;
            vs_.roll = m.roll; vs_.pitch = m.pitch; vs_.yaw = m.yaw;
            vs_.rollspeed = m.rollspeed; vs_.pitchspeed = m.pitchspeed; vs_.yawspeed = m.yawspeed;
            break; }
        case mav::LocalPositionNed::ID: {
            const auto m = mav::LocalPositionNed::unpack(f.payload);
            vs_.have_pos = true; vs_.pos_boot_ms = m.time_boot_ms; vs_.pos_ms = now_;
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
            vs_.have_ekf = true; vs_.ekf_ms = now_; vs_.ekf_flags = m.flags;
            vs_.ekf_vel_var = m.velocity_variance;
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
            vs_.have_rc = true; vs_.rc_ms = now_;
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
            bool was_guided = false, matched = false;
            for (auto it = slots_.begin(); it != slots_.end(); ++it) {
                if (!it->sent || it->command != m.command) continue;
                was_guided = it->command == kCmdSetMode && it->p2 == float(GUIDED);
                slots_.erase(it); matched = true;
                break;
            }
            if (matched && was_guided && drive_ == Drive::ENGAGING) {
                if (m.result == 0) guided_acked_ = true;
                else stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, false);
            }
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

// ---- requests to the autopilot: one slot per key ---------------------------------------------------
void Terminator::request(uint16_t cmd, float p1, float p2, uint8_t tries, uint32_t key2) {
    for (auto& s : slots_) {
        if (s.command == cmd && s.key2 == key2) { s = Slot{cmd, key2, p1, p2, tries, 0, false, 0}; return; }
    }
    const Slot s{cmd, key2, p1, p2, tries, 0, false, 0};
    if (cmd == kCmdMsgInterval) slots_.push_back(s);
    else slots_.insert(slots_.begin(), s);            // arm / mode go out before the stream requests
}

void Terminator::purge_drive_requests() {
    slots_.erase(std::remove_if(slots_.begin(), slots_.end(), [](const Slot& s) {
        return (s.command == kCmdArm && s.p1 > 0.5f) || (s.command == kCmdSetMode && s.p2 != float(HOLD));
    }), slots_.end());
}

void Terminator::pump_commands() {
    if (link_ == Link::DOWN) return;
    for (size_t i = 0; i < slots_.size();) {
        Slot& s = slots_[i];
        if (s.sent && age(s.sent_ms) < cfg_.ack_timeout_ms) { ++i; continue; }
        if (s.sent) {
            // unanswered. Is it already true (the answer was lost)? Then it is done, not repeated.
            const bool is_mode = s.command == kCmdSetMode, is_arm = s.command == kCmdArm;
            const bool satisfied = (is_mode && vs_.mode == uint32_t(s.p2) && vs_.hb_ms >= s.sent_ms) ||
                                   (is_arm && (s.p1 > 0.5f) == vs_.armed && vs_.hb_ms >= s.sent_ms);
            if (satisfied) {
                if (is_mode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING) guided_acked_ = true;
                slots_.erase(slots_.begin() + long(i));
                continue;
            }
            // a GUIDED request is kept (unsent again) until the engage ends: the heartbeat may still show it
            const bool wait_guided = is_mode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING;
            if (s.tries >= s.max_tries) {
                if (wait_guided) { ++i; continue; }
                const uint16_t c = s.command;
                slots_.erase(slots_.begin() + long(i));
                ++ack_timeouts_;
                emit(Ev::ACK_TIMEOUT, c);
                continue;
            }
        }
        mav::CommandLong m;
        m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
        m.command = s.command; m.confirmation = s.tries;
        m.param1 = s.p1; m.param2 = s.p2;
        s.sent = true; s.sent_ms = now_; ++s.tries;
        tx(m);
        ++i;
    }
}

void Terminator::request_streams(bool all) {
    for (auto& s : streams_) {
        const uint64_t period = uint64_t(1000.0f / s.hz);
        const uint64_t quiet = std::max<uint64_t>(3 * period, 2000);
        const bool missing = s.seen ? age(s.rx_ms) > quiet : true;
        const bool may_ask = (!s.requested || age(s.req_ms) > 3000) && (s.seen || s.asks < 3);
        if (!all && !(missing && may_ask)) continue;
        ++s.asks;
        request(kCmdMsgInterval, float(s.id), 1e6f / s.hz, cfg_.ack_tries, s.id);
        s.req_ms = now_; s.requested = true;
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

void Terminator::stop_driving(Drive to, Ev why, bool hold) {
    drive_ = to; last_reason_ = why; out_v_ = out_w_ = 0;
    have_cmd_ = false; guided_acked_ = false;
    purge_drive_requests();
    if (hold) { zero_until_ms_ = now_ + 1000; request(kCmdSetMode, 1, float(HOLD), cfg_.ack_tries); }
    emit(why, vs_.mode, 0, mode_name(vs_.mode));
}

void Terminator::set_cmd(float v, float omega, uint32_t seq, uint64_t now, CmdSource src) {
    enter(now);
    const int s = int(src) & 1;
    // repeated, or a little older (reordered): dropped. Far behind = a restarted publisher: accepted.
    const bool old = have_seq_[s] && (seq == cmd_seq_[s] || (seq < cmd_seq_[s] && cmd_seq_[s] - seq < 1000));
    if (!old && std::isfinite(v) && std::isfinite(omega)) {
        const float cv = std::clamp(v, -cfg_.v_max, cfg_.v_max);
        const float cw = std::clamp(omega, -cfg_.omega_max, cfg_.omega_max);
        if (cv != v || cw != omega) ++clamped_;
        cmd_v_ = cv; cmd_w_ = cw; cmd_seq_[s] = seq; have_seq_[s] = true; cmd_ms_ = now_; have_cmd_ = true;
    }
    leave();
}

void Terminator::set_cmd_ackermann(float v, float steer, float wheelbase, uint32_t seq, uint64_t now) {
    if (!(wheelbase > 0) || !std::isfinite(steer)) return;          // not a command: rule 1 will stop the chair
    set_cmd(v, v * std::tan(steer) / wheelbase, seq, now, CmdSource::ACKERMANN);
}

Refuse Terminator::arm(uint64_t now) {
    enter(now);
    Refuse r = Refuse::OK;
    if (drive_ == Drive::ESTOP) r = Refuse::ESTOP;
    else if (link_ != Link::UP) r = Refuse::LINK;
    else if (drive_ != Drive::IDLE) r = Refuse::BUSY;
    else if (vs_.mode != HOLD) r = Refuse::MODE;
    else if (vs_.system_status >= 5) r = Refuse::FAILSAFE;             // MAV_STATE_CRITICAL and above
    else if (!vs_.have_ekf || (cfg_.hz_ekf > 0 && age(vs_.ekf_ms) > cfg_.data_stale_ms)) r = Refuse::STALE_DATA;
    else if (!(vs_.ekf_flags & kEkfAttitude)) r = Refuse::EKF;
    else if (cfg_.arm_needs_position && !ekf_position_ok()) r = Refuse::EKF;
    else if (have_cmd_ && age(cmd_ms_) < cfg_.cmd_fresh_ms &&
             (std::fabs(cmd_v_) > 0.01f || std::fabs(cmd_w_) > 0.01f)) r = Refuse::CMD_NOT_ZERO;
    else if (!rc_fresh()) r = Refuse::STALE_DATA;
    else if (!sticks_neutral()) r = Refuse::STICKS;
    if (r == Refuse::OK) request(kCmdArm, 1, 0, 1);                    // once: an arm is never repeated blindly
    leave();
    return r;
}

Refuse Terminator::disarm(uint64_t now) {
    enter(now);
    Refuse r = Refuse::OK;
    purge_drive_requests();
    if (link_ == Link::DOWN) r = Refuse::LINK;
    else request(kCmdArm, 0, 0, cfg_.ack_tries);
    leave();
    return r;
}

Refuse Terminator::engage(uint64_t now) {
    enter(now);
    Refuse r = Refuse::OK;
    if (drive_ == Drive::ESTOP) r = Refuse::ESTOP;
    else if (link_ != Link::UP) r = Refuse::LINK;
    else if (drive_ != Drive::IDLE) r = Refuse::BUSY;                  // YIELDED: release() first
    else if (vs_.mode != HOLD) r = Refuse::MODE;                       // any other mode is someone else's
    else if (!vs_.armed) r = Refuse::NOT_ARMED;
    else if (!vs_.have_ekf || (cfg_.hz_ekf > 0 && age(vs_.ekf_ms) > cfg_.data_stale_ms)) r = Refuse::STALE_DATA;
    else if (!ekf_position_ok()) r = Refuse::EKF;
    else if (!rc_fresh()) r = Refuse::STALE_DATA;
    else if (!sticks_neutral()) r = Refuse::STICKS;
    if (r == Refuse::OK) {
        drive_ = Drive::ENGAGING; engage_ms_ = now_; guided_acked_ = false;
        have_cmd_ = false; out_v_ = out_w_ = 0;
        request(kCmdSetMode, 1, float(GUIDED), 1);
    }
    leave();
    return r;
}

void Terminator::disengage(uint64_t now) {
    enter(now);
    if (drive_ != Drive::ESTOP) {
        const bool ours = driving(drive_);                             // only then is the mode ours to change
        purge_drive_requests();
        drive_ = Drive::IDLE; out_v_ = out_w_ = 0; have_cmd_ = false; guided_acked_ = false;
        if (ours && link_ != Link::DOWN) {
            zero_until_ms_ = now_ + 1000;
            request(kCmdSetMode, 1, float(HOLD), cfg_.ack_tries);
        }
    }
    leave();
}

void Terminator::estop(uint64_t now) {
    enter(now);
    if (drive_ != Drive::ESTOP) {                                      // repeated calls change nothing
        emit(Ev::ESTOP);
        drive_ = Drive::ESTOP; last_reason_ = Ev::ESTOP; out_v_ = out_w_ = 0; have_cmd_ = false;
        guided_acked_ = false; zero_while_stale_ = false; hold_on_return_ = false;
        slots_.clear();
        estop_ms_ = now_; estop_tx_done_ = false; estop_confirmed_ = false;
        step();
    }
    leave();
}

Refuse Terminator::release(uint64_t now) {
    enter(now);
    Refuse r = Refuse::OK;
    if (drive_ == Drive::ESTOP && !estop_confirmed_) r = Refuse::ESTOP;   // not yet seen disarmed in HOLD
    else if (drive_ == Drive::ESTOP || drive_ == Drive::YIELDED) { drive_ = Drive::IDLE; emit(Ev::RELEASED); }
    leave();
    return r;
}

Refuse Terminator::set_mode(uint32_t mode, uint64_t now) {
    enter(now);
    Refuse r = Refuse::OK;
    if (mode != HOLD && mode != GUIDED && mode != MANUAL) r = Refuse::MODE;
    else if (drive_ == Drive::ESTOP && mode != HOLD) r = Refuse::ESTOP;
    else if (link_ != Link::UP) r = Refuse::LINK;
    else if (driving(drive_) && mode != HOLD) r = Refuse::BUSY;
    else if (mode == HOLD) {
        if (driving(drive_)) { drive_ = Drive::IDLE; out_v_ = out_w_ = 0; have_cmd_ = false; zero_until_ms_ = now_ + 1000; }
        purge_drive_requests();
        request(kCmdSetMode, 1, float(HOLD), cfg_.ack_tries);
    } else {
        request(kCmdSetMode, 1, float(mode), 1);
    }
    leave();
    return r;
}

void Terminator::tick(uint64_t now) {
    enter(now);
    step();
    leave();
}

void Terminator::step() {
    // --- the link (rule 2). Any frame of the autopilot shows it lives; the heartbeat carries mode and
    // arming, so its own age is bounded too.
    if (link_ != Link::DOWN) {
        const uint64_t quiet = age(vs_.rx_ms);
        if (link_ != Link::STALE && (quiet > cfg_.stale_ms || age(vs_.hb_ms) > cfg_.hb_stale_ms)) set_link(Link::STALE);
        if (link_ == Link::STALE && quiet > cfg_.down_ms) set_link(Link::DOWN);
    }
    if (link_ == Link::SYNC) {
        const Stream* a = stream(mav::Attitude::ID);
        if ((a && a->seen && a->rx_ms >= link_since_) || age(link_since_) > 2000) set_link(Link::UP);
    }
    if (link_ == Link::UP) request_streams(false);       // a missing stream (an autopilot reboot) is asked again
    if (!hb_sent_ || age(last_hb_tx_) >= cfg_.hb_period_ms) {
        mav::Heartbeat hb;
        hb.type = 18; hb.autopilot = kAutopilotInvalid; hb.system_status = 4; hb.mavlink_version = 3;
        tx(hb); last_hb_tx_ = now_; hb_sent_ = true;
    }
    if (zero_while_stale_ && link_ == Link::STALE && age(stale_hold_ms_) >= 1000) {
        stale_hold_ms_ = now_;
        mav::CommandLong m;
        m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
        m.command = kCmdSetMode; m.param1 = 1; m.param2 = float(HOLD);
        tx(m);
    }

    // --- the drive state (rules 1, 4, 6)
    if (drive_ == Drive::ENGAGING) {
        if (guided_acked_ && vs_.mode == GUIDED && vs_.hb_ms >= engage_ms_) {
            // commands from before this instant are forgotten: only a new one moves the chair
            drive_ = Drive::ACTIVE; active_ms_ = now_; have_cmd_ = false; out_v_ = out_w_ = 0;
            emit(Ev::ENGAGED);
        } else if (age(engage_ms_) > cfg_.engage_timeout_ms) {
            stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, vs_.mode == GUIDED);
        }
    }
    if (drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING) {
        const bool heard = age(vs_.rx_ms) < 500;
        if (!vs_.armed) stop_driving(Drive::YIELDED, Ev::YIELD_DISARMED, false);
        else if (vs_.mode != GUIDED) stop_driving(Drive::YIELDED, Ev::YIELD_MODE, false);
        else if (heard && !rc_fresh()) stop_driving(Drive::IDLE, Ev::DATA_STALE, true);
        else if (rc_fresh() && !sticks_neutral()) stop_driving(Drive::YIELDED, Ev::YIELD_STICKS, true);
        else if (heard && cfg_.hz_ekf > 0 && age(vs_.ekf_ms) > cfg_.data_stale_ms) stop_driving(Drive::IDLE, Ev::DATA_STALE, true);
        else {
            const uint64_t a = age(have_cmd_ ? cmd_ms_ : active_ms_);
            if (a > cfg_.cmd_hold_ms) stop_driving(Drive::IDLE, Ev::CMD_HOLD, true);
            else if (have_cmd_ && a > cfg_.cmd_fresh_ms) {
                if (drive_ == Drive::ACTIVE) emit(Ev::CMD_STALE);
                drive_ = Drive::ZEROING;
            } else if (have_cmd_) drive_ = Drive::ACTIVE;
        }
    }
    if (drive_ == Drive::ESTOP && !estop_confirmed_ && link_ != Link::DOWN &&
        (!estop_tx_done_ || age(estop_tx_ms_) >= 500)) {
        // both at once, outside the acknowledged slots, until a heartbeat shows disarmed in HOLD
        estop_tx_done_ = true; estop_tx_ms_ = now_;
        for (const auto& [c, p1, p2] : {std::tuple<uint16_t, float, float>{kCmdArm, 0.0f, kForceMagic},
                                        {kCmdSetMode, 1.0f, float(HOLD)}}) {
            mav::CommandLong m;
            m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
            m.command = c; m.param1 = p1; m.param2 = p2;
            tx(m);
        }
    }
    pump_commands();

    // --- the setpoint stream
    if (link_ != Link::DOWN && (!sp_sent_ || age(last_sp_tx_) >= cfg_.setpoint_period_ms)) {
        const float dt = sp_sent_ ? float(std::min<uint64_t>(age(last_sp_tx_), 200)) * 1e-3f : 0.0f;
        last_sp_tx_ = now_; sp_sent_ = true;
        if (drive_ == Drive::ACTIVE && have_cmd_) {
            out_v_ = slew(out_v_, cmd_v_, cfg_.accel_max, cfg_.decel_max, dt);
            out_w_ = slew(out_w_, cmd_w_, cfg_.alpha_max, cfg_.alpha_max, dt);
            send_setpoint(out_v_, out_w_);
        } else if (drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING) {
            out_v_ = slew(out_v_, 0, cfg_.accel_max, cfg_.decel_max, dt);
            out_w_ = slew(out_w_, 0, cfg_.alpha_max, cfg_.alpha_max, dt);
            send_setpoint(out_v_, out_w_);
        } else if ((drive_ == Drive::ESTOP && !estop_confirmed_) || zero_while_stale_ || now_ < zero_until_ms_) {
            send_setpoint(0, 0);
        }
    }
}

Health Terminator::health(uint64_t now) const {
    const uint64_t n = std::max(now, now_);
    Health h;
    h.link = link_; h.drive = drive_; h.hb_age_ms = vs_.hb_count && n >= vs_.hb_ms ? n - vs_.hb_ms : 0;
    h.rx = parser_.stats(); h.tx_frames = tx_frames_; h.setpoints = setpoints_;
    h.clamped = clamped_; h.ack_timeouts = ack_timeouts_; h.last_reason = last_reason_;
    return h;
}

Ego Terminator::ego(uint64_t now) const {
    const uint64_t n = std::max(now, now_);
    auto fresh = [&](uint64_t t) { return n < t || n - t < 500; };
    Ego g;
    g.valid = link_ == Link::UP && vs_.have_pos && vs_.have_att && fresh(vs_.pos_ms) && fresh(vs_.att_ms) &&
              ekf_position_ok();
    g.x = vs_.e; g.y = vs_.n; g.z = -vs_.d;
    g.heading = std::remainder(kPi / 2 - double(vs_.yaw), 2 * kPi);
    g.speed = vs_.vn * std::cos(vs_.yaw) + vs_.ve * std::sin(vs_.yaw);
    g.yaw_rate = -vs_.yawspeed;
    g.boot_ms = vs_.pos_boot_ms;
    return g;
}

}  // namespace mavcore
