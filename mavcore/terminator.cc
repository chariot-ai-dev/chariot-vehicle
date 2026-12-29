#include "mavcore/terminator.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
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
constexpr uint8_t kStatusCritical = 5;                // MAV_STATE_CRITICAL and above: ArduRover's failsafes
constexpr int32_t kReorderMs = 2000;                  // a sample this much older is a late one; older still: a restart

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
constexpr uint64_t kKeyHeartbeat = 1, kKeySetpoint = 2;       // commands: their number << 32
constexpr uint64_t key_of(uint16_t cmd) { return uint64_t(cmd) << 32; }

struct SendAll : Outbox {
    Terminator::SendFn f;
    explicit SendAll(Terminator::SendFn g) : f(std::move(g)) {}
    bool send(Out, uint64_t, const uint8_t* d, size_t n, uint64_t, uint64_t) override { if (f) f(d, n); return true; }
    bool pending(uint64_t) override { return false; }
    void cancel(uint64_t) override {}
    void cancel_motion() override {}
    void cancel_all() override {}
};

bool driving(Drive d) { return d == Drive::ENGAGING || d == Drive::ACTIVE; }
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
                 case Refuse::CONFIG: return "CONFIG"; default: return "STALE_DATA"; }
}
const char* to_string(CmdRefuse r) {
    switch (r) { case CmdRefuse::OK: return "OK"; case CmdRefuse::UNDATED: return "UNDATED";
                 case CmdRefuse::EXPIRED: return "EXPIRED"; case CmdRefuse::FUTURE: return "FUTURE";
                 case CmdRefuse::ORDER: return "ORDER"; case CmdRefuse::INVALID: return "INVALID";
                 case CmdRefuse::UNSUPPORTED: return "UNSUPPORTED"; case CmdRefuse::OTHER_FEED: return "OTHER_FEED";
                 default: return "DISABLED"; }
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
        case Ev::REPLY: return "REPLY"; case Ev::WITHDRAWN: return "WITHDRAWN";
        case Ev::CONDITION_LOST: return "CONDITION_LOST"; case Ev::CMD_REFUSED: return "CMD_REFUSED";
        default: return "ENGAGE_FAILED";
    }
}

std::string config_error(const Config& c) {
    if (!c.error.empty()) return c.error;
    std::string e;
    auto in = [&](const char* name, double v, double lo, double hi) {
        if (!e.empty() || (v >= lo && v <= hi)) return;                       // NaN is in no range
        char b[64]; std::snprintf(b, sizeof b, "%s = %g: not in %g..%g", name, v, lo, hi); e = b;
    };
    in("sysid", c.sysid, 1, 255); in("compid", c.compid, 1, 255); in("vehicle_sysid", c.vehicle_sysid, 1, 255);
    in("v_max", c.v_max, 0.01, 10); in("omega_max", c.omega_max, 0.01, 10);
    in("accel_max", c.accel_max, 0.01, 20); in("decel_max", c.decel_max, 0.01, 20); in("alpha_max", c.alpha_max, 0.01, 50);
    in("wheelbase", c.wheelbase, 0.01, 10); in("steer_max", c.steer_max, 0.01, 1.5);           // below pi / 2
    in("setpoint_period_ms", c.setpoint_period_ms, 10, 100);
    in("cmd_fresh_ms", c.cmd_fresh_ms, 2.0 * c.setpoint_period_ms, 300);      // 300 ms is the owner's rule: never more
    in("first_cmd_ms", c.first_cmd_ms, c.cmd_fresh_ms, 10000);
    in("stale_ms", c.stale_ms, 200, 5000); in("hb_stale_ms", c.hb_stale_ms, c.stale_ms, 10000);
    in("down_ms", c.down_ms, c.stale_ms + 1.0, 60000);
    in("data_stale_ms", c.data_stale_ms, 200, 5000);
    in("rc_steer_ch", c.rc_steer_ch, 0, 8); in("rc_thr_ch", c.rc_thr_ch, 0, 8);                // 0: there is none
    if (e.empty() && c.rc_steer_ch != 0 && c.rc_steer_ch == c.rc_thr_ch) e = "rc_steer_ch = rc_thr_ch";
    in("rc_deadband", c.rc_deadband, 1, 400);
    for (const auto& [n, hz] : {std::pair<const char*, float>{"hz_attitude", c.hz_attitude}, {"hz_local_pos", c.hz_local_pos},
             {"hz_global_pos", c.hz_global_pos}, {"hz_gps", c.hz_gps}, {"hz_ekf", c.hz_ekf}, {"hz_sys", c.hz_sys},
             {"hz_battery", c.hz_battery}, {"hz_rc", c.hz_rc}, {"hz_servo", c.hz_servo}})
        if (hz != 0) in(n, hz, 0.1, 50);
    return e;
}

Terminator::Terminator(Config cfg, SendFn send, EventFn ev) : Terminator(cfg, *new SendAll(std::move(send)), std::move(ev)) {
    own_out_.reset(out_);
}

Terminator::Terminator(Config cfg, Outbox& out, EventFn ev)
    : config_error_(mavcore::config_error(cfg)), cfg_(config_error_.empty() ? cfg : Config{}), out_(&out), ev_(std::move(ev)) {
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
    if (depth_++ == 0) check_deadlines();              // before the entry's own data
}
void Terminator::leave() {
    if (depth_ == 1 && kick_) step();                  // a stop does not wait for the next tick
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
bool Terminator::tx(const M& m, Out kind, uint64_t key, uint64_t expires) {
    uint8_t buf[mav::kMaxFrame];
    const size_t n = mav::encode_msg(cfg_.sysid, cfg_.compid, tx_seq_++, m, buf);
    const bool taken = out_->send(kind, key, buf, n, now_, expires);
    tx_frames_ += taken;
    return taken;
}

bool Terminator::tx_command(uint16_t cmd, float p1, float p2, uint8_t confirmation, uint64_t key, bool stop,
                            uint64_t expires) {
    mav::CommandLong m;
    m.target_system = vs_.vsysid; m.target_component = vs_.vcompid;
    m.command = cmd; m.confirmation = confirmation; m.param1 = p1; m.param2 = p2;
    return tx(m, stop ? Out::STOP : Out::CONTROL, key, expires);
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

Refuse Terminator::ekf_state() const {
    if (!vs_.have_ekf || (cfg_.hz_ekf > 0 && age(vs_.ekf_ms) > cfg_.data_stale_ms)) return Refuse::STALE_DATA;
    return ekf_position_ok() ? Refuse::OK : Refuse::EKF;
}

Refuse Terminator::rc_state() const {
    if (!rc_fresh()) return Refuse::STALE_DATA;      // unknown is not neutral
    if (!vs_.have_rc) return Refuse::OK;             // RC not requested
    if (vs_.rc_count == 0) return rc_seen_ ? Refuse::STALE_DATA : Refuse::OK;      // no receiver, or one that has gone
    bool missing = false;
    for (uint8_t ch : {cfg_.rc_steer_ch, cfg_.rc_thr_ch}) {
        if (ch == 0) continue;
        const uint16_t v = ch <= vs_.rc_count && ch <= 8 ? vs_.rc[ch - 1] : 0xFFFF;
        if (v == 0 || v == 0xFFFF) missing = true;   // there is a receiver, but this channel says nothing
        else if (std::abs(int(v) - 1500) > int(cfg_.rc_deadband)) return Refuse::STICKS;
    }
    return missing ? Refuse::STALE_DATA : Refuse::OK;
}

void Terminator::on_bytes(const uint8_t* data, size_t n, uint64_t now) {
    enter(now);
    if (!in_feed_) rx_now_ = std::min(now, now_);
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

void Terminator::disconnected(uint64_t now) {
    enter(now);
    lost();                                              // samples, requests, unsent frames
    parser_.reset(); rx_defer_.clear();
    hb_sent_ = false;                                    // the new connection hears from us at once
    if (!estop_confirmed_) estop_tx_done_ = false;       // and gets an e-stop that nobody has confirmed
    leave();
}

void Terminator::lost() {
    if (link_ == Link::SYNC || link_ == Link::UP) set_link(Link::STALE);   // who listens for STALE as a stop hears it
    set_link(Link::DOWN);
}

void Terminator::forget_vehicle() {
    VehicleState v;                                      // vsysid = 0: telemetry counts again after a heartbeat
    v.mode = vs_.mode; v.armed = vs_.armed;
    v.hb_ms = vs_.hb_ms; v.rx_ms = vs_.rx_ms; v.hb_count = vs_.hb_count;
    vs_ = v;
    for (auto& s : streams_) { s.seen = false; s.requested = false; s.asks = 0; }
}

// The autopilot's own clock orders its samples; the difference is signed, so its wrap after 49 days is no step
// back. A small step back is a late frame. A large one: another boot, and what we knew is of the one before.
bool Terminator::newer(bool have, uint32_t last, uint32_t boot) {
    const int32_t d = int32_t(boot - last);
    if (!have || d >= 0) return true;
    if (d < -kReorderMs) lost();
    return false;
}

void Terminator::clear_slots() {
    for (const auto& s : slots_) {
        withdraw(s, Refuse::LINK, "the link is down");
        // an unanswered HOLD is still wanted: if the autopilot comes back in GUIDED, it is asked again
        if (s.command == kCmdSetMode && s.stop()) hold_on_return_ = true;
        out_->cancel(s.key());
    }
    slots_.clear();
}

void Terminator::set_link(Link l) {
    if (l == link_) return;
    link_ = l; link_since_ = now_;
    switch (l) {
        case Link::SYNC: emit(Ev::LINK_SYNC); request_streams(true); break;
        case Link::UP:   emit(Ev::LINK_UP); break;
        case Link::STALE:
            emit(Ev::LINK_STALE);
            // rule 2: stop driving; zeros and HOLD keep going out until DOWN; nothing resumes by itself
            if (driving(drive_)) {
                end_drive(Drive::IDLE, false); last_reason_ = Ev::LINK_STALE;
                zero_while_stale_ = true; hold_on_return_ = true; stale_hold_ms_ = now_;
                // the autopilot may still hear us
                tx_command(kCmdSetMode, 1, float(HOLD), 0, key_of(kCmdSetMode), true, kNever);
            } else {
                purge_drive_requests(Refuse::LINK, "the link is stale"); out_->cancel_motion();
                // the end of our drive is not confirmed yet: the same, going on from the HOLD that is out
                for (auto it = slots_.begin(); it != slots_.end(); ++it) {
                    if (!it->ours) continue;
                    zero_while_stale_ = true; hold_on_return_ = true;
                    stale_hold_ms_ = it->sent ? it->sent_ms : now_;
                    slots_.erase(it);
                    break;
                }
            }
            break;
        case Link::DOWN:
            emit(Ev::LINK_DOWN);
            clear_slots(); out_->cancel_all(); forget_vehicle();
            zero_while_stale_ = false; zero_until_ms_ = 0;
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
        vs_.hb_ms = vs_.rx_ms = rx_now_; ++vs_.hb_count; vs_.have_hb = true;
        if (mode_changed) emit(Ev::MODE, vs_.mode, 0, mode_name(vs_.mode));
        if (armed_changed) emit(armed ? Ev::ARMED : Ev::DISARMED);
        if (link_ == Link::DOWN || link_ == Link::STALE) set_link(Link::SYNC);
        if (hold_on_return_) {
            // we were driving when the autopilot went silent: leave the mode we had asked for
            hold_on_return_ = false; zero_while_stale_ = false;
            if (vs_.mode == GUIDED && !driving(drive_)) request_hold(true);
        }
        // rule 4, on receipt: a later heartbeat, even of the same batch, does not undo a takeover
        if (driving(drive_)) {
            const bool guided = vs_.mode == GUIDED;
            const bool granted = drive_ != Drive::ENGAGING || guided_acked_ || guided_seen_;
            if (!vs_.armed) stop_driving(Drive::YIELDED, Ev::YIELD_DISARMED, false);
            else if (!guided && (granted || vs_.mode != HOLD)) stop_driving(Drive::YIELDED, Ev::YIELD_MODE, false);
            else if (drive_ == Drive::ACTIVE && vs_.system_status >= kStatusCritical)
                stop_driving(Drive::IDLE, Ev::CONDITION_LOST, true, int32_t(Refuse::FAILSAFE), "the autopilot is in a failsafe");
            else if (guided) guided_seen_ = true;
        } else if (vs_.mode == GUIDED && now_ < undo_guided_until_ms_) {
            undo_guided_until_ms_ = 0;                                 // our GUIDED came through after its engage had ended
            request_hold(true);
        }
        if (drive_ == Drive::ESTOP && estop_tx_done_ && !vs_.armed && vs_.mode == HOLD) estop_confirmed_ = true;
        return;
    }
    if (vs_.vsysid == 0 || f.sysid != vs_.vsysid || f.compid != vs_.vcompid) return;
    vs_.rx_ms = rx_now_;
    if (Stream* s = stream(f.msgid)) { s->rx_ms = rx_now_; s->seen = true; s->asks = 0; }
    switch (f.msgid) {
        case mav::Attitude::ID: {
            const auto m = mav::Attitude::unpack(f.payload);
            if (!std::isfinite(m.roll + m.pitch + m.yaw + m.rollspeed + m.pitchspeed + m.yawspeed)) break;
            if (!newer(vs_.have_att, vs_.att_boot_ms, m.time_boot_ms)) break;
            vs_.have_att = true; vs_.att_boot_ms = m.time_boot_ms; vs_.att_ms = rx_now_;
            vs_.roll = m.roll; vs_.pitch = m.pitch; vs_.yaw = m.yaw;
            vs_.rollspeed = m.rollspeed; vs_.pitchspeed = m.pitchspeed; vs_.yawspeed = m.yawspeed;
            break; }
        case mav::LocalPositionNed::ID: {
            const auto m = mav::LocalPositionNed::unpack(f.payload);
            if (!std::isfinite(m.x + m.y + m.z + m.vx + m.vy + m.vz)) break;
            if (!newer(vs_.have_pos, vs_.pos_boot_ms, m.time_boot_ms)) break;
            vs_.have_pos = true; vs_.pos_boot_ms = m.time_boot_ms; vs_.pos_ms = rx_now_;
            vs_.n = m.x; vs_.e = m.y; vs_.d = m.z; vs_.vn = m.vx; vs_.ve = m.vy; vs_.vd = m.vz;
            break; }
        case mav::GlobalPositionInt::ID: {
            const auto m = mav::GlobalPositionInt::unpack(f.payload);
            vs_.have_gpos = true; vs_.gpos_ms = rx_now_;
            vs_.lat = m.lat * 1e-7; vs_.lon = m.lon * 1e-7; vs_.alt = m.alt * 1e-3f;
            break; }
        case mav::GpsRawInt::ID: {
            const auto m = mav::GpsRawInt::unpack(f.payload);
            vs_.have_gps = true; vs_.gps_ms = rx_now_;
            vs_.gps_fix = m.fix_type; vs_.gps_sats = m.satellites_visible; vs_.gps_eph = m.eph;
            break; }
        case mav::EkfStatusReport::ID: {
            const auto m = mav::EkfStatusReport::unpack(f.payload);
            vs_.have_ekf = true; vs_.ekf_ms = rx_now_; vs_.ekf_flags = m.flags;
            vs_.ekf_vel_var = m.velocity_variance;
            vs_.ekf_pos_var = m.pos_horiz_variance; vs_.ekf_compass_var = m.compass_variance;
            if (drive_ == Drive::ACTIVE && ekf_state() == Refuse::EKF)
                stop_driving(Drive::IDLE, Ev::CONDITION_LOST, true, int32_t(Refuse::EKF), "the EKF has no position");
            break; }
        case mav::SysStatus::ID: {
            const auto m = mav::SysStatus::unpack(f.payload);
            vs_.sensors_present = m.onboard_control_sensors_present;
            vs_.sensors_enabled = m.onboard_control_sensors_enabled;
            vs_.sensors_health = m.onboard_control_sensors_health;
            vs_.have_sys = true; vs_.sys_ms = rx_now_;
            vs_.battery_v = m.voltage_battery == 0xFFFF ? kUnknown : m.voltage_battery * 1e-3f;
            vs_.battery_a = m.current_battery == -1 ? kUnknown : m.current_battery * 1e-2f;
            vs_.battery_pct = m.battery_remaining;
            break; }
        case mav::BatteryStatus::ID: {
            const auto m = mav::BatteryStatus::unpack(f.payload);
            if (m.id == 0) vs_.battery_pct = m.battery_remaining;
            break; }
        case mav::RcChannels::ID: {
            const auto m = mav::RcChannels::unpack(f.payload);
            vs_.have_rc = true; vs_.rc_ms = rx_now_;
            vs_.rc_count = m.chancount; vs_.rc_rssi = m.rssi;
            const uint16_t ch[8] = {m.chan1_raw, m.chan2_raw, m.chan3_raw, m.chan4_raw,
                                    m.chan5_raw, m.chan6_raw, m.chan7_raw, m.chan8_raw};
            std::copy(ch, ch + 8, vs_.rc);
            rc_seen_ |= m.chancount > 0;
            // rule 6, on receipt: sticks that are neutral again in the next report did take over
            if (!driving(drive_) || !rc_fresh()) break;
            if (rc_state() == Refuse::STICKS) stop_driving(Drive::YIELDED, Ev::YIELD_STICKS, true);
            else if (rc_state() != Refuse::OK && drive_ == Drive::ACTIVE)
                stop_driving(Drive::IDLE, Ev::DATA_STALE, true, 0, "a stick channel has no value");
            break; }
        case mav::ServoOutputRaw::ID: {
            const auto m = mav::ServoOutputRaw::unpack(f.payload);
            vs_.have_servo = true; vs_.servo_ms = rx_now_;
            vs_.servo[0] = m.servo1_raw; vs_.servo[1] = m.servo2_raw;
            vs_.servo[2] = m.servo3_raw; vs_.servo[3] = m.servo4_raw;
            break; }
        case mav::CommandAck::ID: {
            const auto m = mav::CommandAck::unpack(f.payload);
            // the answer to someone else's command: ArduPilot addresses it (0: not addressed)
            if ((m.target_system && m.target_system != cfg_.sysid) || (m.target_component && m.target_component != cfg_.compid)) break;
            auto it = std::find_if(slots_.begin(), slots_.end(), [&](const Slot& s) {
                return s.command == m.command && s.sent && !unsent(s); });
            if (m.result == 5) {                                        // IN_PROGRESS: the answer is still to come
                if (it != slots_.end() && age(it->asked_ms) < cfg_.engage_timeout_ms) it->sent_ms = now_;
                break;
            }
            bool was_guided = false; const bool matched = it != slots_.end();
            if (matched) {
                was_guided = it->command == kCmdSetMode && it->p2 == float(GUIDED);
                // An ACK names only the command number, so an old or repeated one looks like this one's. A stop is
                // therefore done when a heartbeat shows it, not when an ACK says so.
                if (!it->stop()) { out_->cancel(it->key()); slots_.erase(it); }
                else if (m.result == 0) { out_->cancel(it->key()); it->acked = true; it->hb_acked = vs_.hb_count; }
            }
            if (matched && was_guided && drive_ == Drive::ENGAGING) {
                if (m.result == 0) guided_acked_ = true;
                else {
                    stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, false);
                    undo_guided_until_ms_ = now_ + cfg_.engage_timeout_ms;       // if that was not this GUIDED's answer
                }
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
    Slot s{cmd, key2, p1, p2, tries, 0, false, 0, now_};
    s.from = vs_.mode;
    if (s.stop()) kick_ = true;
    for (auto& o : slots_) {
        if (o.command != cmd || o.key2 != key2) continue;
        withdraw(o, Refuse::BUSY, "superseded");
        out_->cancel(o.key()); o = s;
        return;
    }
    if (cmd == kCmdMsgInterval) slots_.push_back(s);
    else slots_.insert(slots_.begin(), s);            // arm / mode go out before the stream requests
}

void Terminator::request_hold(bool ours) {
    request(kCmdSetMode, 1, float(HOLD), cfg_.ack_tries);
    if (!ours) return;
    for (auto& s : slots_) if (s.command == kCmdSetMode) { s.ours = true; s.from = GUIDED; }
}

void Terminator::withdraw(const Slot& s, Refuse why, const char* text) {
    if (s.command != kCmdMsgInterval && !s.ours && unsent(s)) emit(Ev::WITHDRAWN, s.command, int32_t(why), text);
}

void Terminator::purge_drive_requests(Refuse why, const char* text) {
    for (auto it = slots_.begin(); it != slots_.end();) {
        if (it->command == kCmdMsgInterval || it->stop()) { ++it; continue; }
        withdraw(*it, why, text);
        out_->cancel(it->key());
        it = slots_.erase(it);
    }
}

// An arm or a mode is asked for under conditions, and waits for the pump or for room in the channel. As long
// as it has not left, the conditions must hold; and what waits too long is not sent late.
void Terminator::check_requests() {
    for (size_t i = 0; i < slots_.size();) {
        const Slot s = slots_[i];
        if (s.command == kCmdMsgInterval || s.stop() || !unsent(s)) { ++i; continue; }
        const bool guided_engage = s.command == kCmdSetMode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING;
        Refuse r = s.command == kCmdArm ? arm_blocked() : guided_engage ? engage_blocked()
                   : link_ != Link::UP  ? Refuse::LINK  : Refuse::OK;
        if (r == Refuse::OK && age(s.asked_ms) >= cfg_.ack_timeout_ms) r = Refuse::BUSY;      // no room in the channel
        if (r == Refuse::OK) { ++i; continue; }
        withdraw(s, r, to_string(r));
        out_->cancel(s.key());
        slots_.erase(slots_.begin() + long(i));
        if (guided_engage) stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, false, int32_t(r), std::string("not sent: ") + to_string(r));
        i = 0;                                         // the slots may have changed
    }
}

// Shown by a heartbeat that came after the request had left. A HOLD that is to end GUIDED is also done if the mode
// is a third one: someone else chose it, and another HOLD would take it from him.
bool Terminator::effect_seen(const Slot& s) const {
    if (!s.sent || vs_.hb_count <= s.hb_sent) return false;
    if (s.command == kCmdArm) return (s.p1 > 0.5f) == vs_.armed;
    if (s.command == kCmdSetMode)
        return vs_.mode == uint32_t(s.p2) || (s.stop() && vs_.mode != s.from && vs_.mode != GUIDED);
    const Stream* m = nullptr;
    for (const auto& x : streams_) if (x.id == s.key2) m = &x;
    return m && m->seen && m->rx_ms >= s.sent_ms;
}

void Terminator::pump_commands() {
    if (link_ == Link::DOWN) return;
    check_requests();
    // the ACKs of the stream requests are alike: one at a time, or an answer counts for the wrong stream
    bool interval_out = false;
    for (const auto& s : slots_) interval_out |= s.command == kCmdMsgInterval && s.sent;
    for (size_t i = 0; i < slots_.size();) {
        Slot& s = slots_[i];
        const bool interval = s.command == kCmdMsgInterval;
        if (s.sent && out_->pending(s.key())) {        // not left yet: nobody can have answered
            s.sent_ms = now_;
            if (s.tries <= 1) s.hb_sent = vs_.hb_count;
            ++i; continue;
        }
        if (!s.sent && ((interval && interval_out) || now_ < s.not_before)) { ++i; continue; }
        // accepted: the next heartbeat says whether it is so. If not, that ACK was another command's
        const bool refuted = s.acked && vs_.hb_count > s.hb_acked && !effect_seen(s);
        const bool settled = s.acked && effect_seen(s);
        if (s.sent && !settled && !refuted && (s.acked || age(s.sent_ms) < cfg_.ack_timeout_ms)) { ++i; continue; }
        if (s.sent) {
            // unanswered. Is it already true (the answer was lost)? Then it is done, not repeated.
            const bool is_guided = s.command == kCmdSetMode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING;
            if (settled || effect_seen(s)) {
                if (is_guided) guided_acked_ = true;
                if (interval) interval_out = false;
                slots_.erase(slots_.begin() + long(i));
                continue;
            }
            if (s.tries >= s.max_tries) {
                // a GUIDED request is kept (not sent again) until the engage ends: the heartbeat may still show it
                if (is_guided) { ++i; continue; }
                const uint16_t c = s.command;
                if (interval) interval_out = false;
                slots_.erase(slots_.begin() + long(i));
                ++ack_timeouts_;
                emit(Ev::ACK_TIMEOUT, c);
                continue;
            }
        }
        const bool once = !s.stop() && !interval;
        if (tx_command(s.command, s.p1, s.p2, s.tries, s.key(), s.stop(), once ? s.asked_ms + cfg_.ack_timeout_ms : kNever)) {
            if (!s.sent) s.hb_sent = vs_.hb_count;
            s.sent = true; s.sent_ms = now_; ++s.tries; s.acked = false;
            interval_out |= interval;
        } else {
            for (auto& o : slots_)                     // refused by the channel: not sent, and not at every tick
                if (o.key() == s.key() || (interval && o.command == kCmdMsgInterval)) o.not_before = now_ + 100;
        }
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
    uint64_t expires = now_ + cfg_.setpoint_ttl_ms;
    if (have_cmd_) expires = std::min(expires, cmd_ms_ + cfg_.cmd_fresh_ms);
    tx(m, Out::MOTION, kKeySetpoint, expires);
}

bool Terminator::guided_unsettled() const {
    if (drive_ != Drive::ENGAGING || guided_acked_ || guided_seen_) return false;
    for (const auto& s : slots_)
        if (s.command == kCmdSetMode && s.p2 == float(GUIDED)) return s.sent && !out_->pending(s.key());
    return false;
}

void Terminator::end_drive(Drive to, bool hold) {
    if (guided_unsettled()) undo_guided_until_ms_ = now_ + cfg_.engage_timeout_ms;
    drive_ = to; out_v_ = out_w_ = 0; have_cmd_ = false; owner_ = -1; guided_acked_ = guided_seen_ = false;
    out_->cancel_motion();
    purge_drive_requests();
    if (hold && link_ != Link::DOWN) {
        zero_until_ms_ = now_ + 1000; sp_sent_ = false;                // the first zero at once
        request_hold(true);
    }
}

void Terminator::stop_driving(Drive to, Ev why, bool hold, int32_t value, std::string text) {
    end_drive(to, hold);
    last_reason_ = why;
    emit(why, vs_.mode, value, text.empty() ? std::string(mode_name(vs_.mode)) : std::move(text));
}

// Every refusal is counted; an event at once, then at most one a second per reason.
void Terminator::refuse_cmd(CmdRefuse r, const std::string& what, bool at_once) {
    ++cmds_refused_; last_cmd_refuse_ = r;
    Refused& q = refused_[size_t(r)];
    ++q.n;
    if (!at_once && q.said && age(q.said_ms) < 1000) return;
    emit(Ev::CMD_REFUSED, uint32_t(r), int32_t(std::min<uint64_t>(q.n, 0x7FFFFFFF)), what);
    q.n = 0; q.said = true; q.said_ms = now_;
}

// `form`: what is wrong with its content, OK: nothing. The date decides first: an old command says nothing about now.
CmdRefuse Terminator::take(int feed, float v, float w, uint64_t ts, uint32_t seq, CmdRefuse form, const std::string& what) {
    Feed& f = feeds_[feed];
    const bool ours = drive_ == Drive::ACTIVE && owner_ == feed;
    CmdRefuse r = CmdRefuse::OK;
    if (form == CmdRefuse::DISABLED) r = form;
    else if (ts == 0) r = CmdRefuse::UNDATED;
    else if (ts > now_) r = CmdRefuse::FUTURE;
    else if (now_ - ts >= cfg_.cmd_fresh_ms) r = CmdRefuse::EXPIRED;
    else if (f.have && (ts < f.ts || (ts == f.ts && seq <= f.seq))) r = CmdRefuse::ORDER;
    if (r != CmdRefuse::OK) { refuse_cmd(r, what, false); return r; }
    f.have = true; f.ts = ts; f.seq = seq; f.moves = false;
    if (drive_ == Drive::ACTIVE && owner_ >= 0 && !ours) { refuse_cmd(CmdRefuse::OTHER_FEED, what, false); return CmdRefuse::OTHER_FEED; }
    if (form == CmdRefuse::OK && !(std::isfinite(v) && std::isfinite(w))) form = CmdRefuse::INVALID;
    if (form != CmdRefuse::OK) {
        // the feed that drives wants something else than what we do, and we cannot tell what: not one step further
        refuse_cmd(form, ours ? what + ": the drive ends" : what, ours);
        if (ours) { end_drive(Drive::IDLE, true); last_reason_ = Ev::CMD_REFUSED; }
        return form;
    }
    // rule 7: v and omega by the same factor, so the path keeps its curvature
    const float k = std::min({1.0f, cfg_.v_max / std::fabs(v), cfg_.omega_max / std::fabs(w)});      // x / 0 = inf
    if (k < 1.0f) {
        ++clamped_;
        if (!f.clamped && (f.said_ms == 0 || age(f.said_ms) >= 1000)) {
            char b[64]; std::snprintf(b, sizeof b, "v %.2f omega %.2f scaled by %.2f", double(v), double(w), double(k));
            emit(Ev::CLAMPED, 0, 0, b); f.said_ms = now_;
        }
        v *= k; w *= k;
    }
    f.clamped = k < 1.0f;
    f.moves = std::fabs(v) > 0.01f || std::fabs(w) > 0.01f;
    if (drive_ == Drive::ACTIVE && ts >= active_ms_) {   // one made before the engage took effect moves nothing
        owner_ = feed; have_cmd_ = true; cmd_ms_ = ts;
        cmd_v_ = v; cmd_w_ = w;
    }
    return r;
}

CmdRefuse Terminator::set_cmd(const TwistCmd& c, uint64_t now) {
    enter(now);
    const CmdRefuse r = take(0, c.v, c.omega, c.ts_ms, c.seq, CmdRefuse::OK, "drive command");
    leave();
    return r;
}

CmdRefuse Terminator::set_cmd(const SteerCmd& c, uint64_t now) {
    enter(now);
    CmdRefuse form = CmdRefuse::OK; std::string what = "ackermann command";
    if (!cfg_.accept_ackermann) form = CmdRefuse::DISABLED;
    else if (c.path != 0) { form = CmdRefuse::UNSUPPORTED; what += ", path " + std::to_string(c.path); }
    else if (!(std::fabs(c.steer) <= cfg_.steer_max)) { form = CmdRefuse::INVALID; what += ", steer"; }      // NaN too
    const float w = form == CmdRefuse::OK ? c.v * std::tan(c.steer) / cfg_.wheelbase : 0.0f;
    const CmdRefuse r = take(1, c.v, w, c.ts_ms, c.seq, form, what);
    leave();
    return r;
}

Refuse Terminator::arm_blocked() const {
    if (!config_error_.empty()) return Refuse::CONFIG;
    if (link_ != Link::UP) return Refuse::LINK;
    if (vs_.mode != HOLD) return Refuse::MODE;
    if (vs_.system_status >= kStatusCritical) return Refuse::FAILSAFE;
    if (!vs_.have_ekf || (cfg_.hz_ekf > 0 && age(vs_.ekf_ms) > cfg_.data_stale_ms)) return Refuse::STALE_DATA;
    if (!(vs_.ekf_flags & kEkfAttitude)) return Refuse::EKF;
    if (cfg_.arm_needs_position && !ekf_position_ok()) return Refuse::EKF;
    for (const Feed& f : feeds_) if (f.moves && age(f.ts) < cfg_.cmd_fresh_ms) return Refuse::CMD_NOT_ZERO;
    return rc_state();
}

Refuse Terminator::engage_blocked() const {
    if (!config_error_.empty()) return Refuse::CONFIG;
    if (link_ != Link::UP) return Refuse::LINK;
    // HOLD: any other mode is someone else's. GUIDED: only once we got it, at activation
    const bool ours = drive_ == Drive::ENGAGING && guided_acked_ && vs_.mode == GUIDED;
    if (vs_.mode != HOLD && !ours) return Refuse::MODE;
    if (other_mode_asked_ && vs_.hb_ms <= other_mode_ms_) return Refuse::MODE;
    if (!vs_.armed || (disarm_asked_ && vs_.hb_ms <= disarm_ms_)) return Refuse::NOT_ARMED;
    if (vs_.system_status >= kStatusCritical) return Refuse::FAILSAFE;
    const Refuse e = ekf_state();
    return e != Refuse::OK ? e : rc_state();
}

Refuse Terminator::arm(uint64_t now) {
    enter(now);
    const Refuse r = !config_error_.empty() ? Refuse::CONFIG
                   : drive_ == Drive::ESTOP ? Refuse::ESTOP : link_ != Link::UP ? Refuse::LINK
                   : drive_ != Drive::IDLE  ? Refuse::BUSY  : arm_blocked();
    if (r == Refuse::OK) request(kCmdArm, 1, 0, 1);                    // once: an arm is never repeated blindly
    leave();
    return r;
}

Refuse Terminator::disarm(uint64_t now) {
    enter(now);
    Refuse r = Refuse::OK;
    if (driving(drive_)) end_drive(Drive::IDLE, true);                 // HOLD too: the autopilot may refuse the disarm
    else purge_drive_requests();
    disarm_asked_ = true; disarm_ms_ = now_;
    if (link_ == Link::DOWN) r = Refuse::LINK;
    else request(kCmdArm, 0, 0, cfg_.ack_tries);
    leave();
    return r;
}

Refuse Terminator::engage(uint64_t now) {
    enter(now);
    const Refuse r = !config_error_.empty() ? Refuse::CONFIG
                   : drive_ == Drive::ESTOP ? Refuse::ESTOP : link_ != Link::UP ? Refuse::LINK
                   : drive_ != Drive::IDLE  ? Refuse::BUSY  : engage_blocked();   // YIELDED: release() first
    if (r == Refuse::OK) {
        drive_ = Drive::ENGAGING; engage_ms_ = now_; guided_acked_ = guided_seen_ = false;
        have_cmd_ = false; owner_ = -1; out_v_ = out_w_ = 0; undo_guided_until_ms_ = 0; zero_until_ms_ = 0;
        request(kCmdSetMode, 1, float(GUIDED), 1);
    }
    leave();
    return r;
}

void Terminator::disengage(uint64_t now) {
    enter(now);
    if (driving(drive_)) end_drive(Drive::IDLE, true);                 // only then is the mode ours to change
    else if (drive_ != Drive::ESTOP) purge_drive_requests();           // YIELDED stays: release() ends it
    leave();
}

void Terminator::estop(uint64_t now) {
    enter(now);
    if (drive_ != Drive::ESTOP) {                                      // repeated calls change nothing
        emit(Ev::ESTOP);
        end_drive(Drive::ESTOP, false); last_reason_ = Ev::ESTOP;
        zero_while_stale_ = false; hold_on_return_ = false; undo_guided_until_ms_ = 0;
        for (const auto& s : slots_) withdraw(s, Refuse::ESTOP, "e-stop");
        slots_.clear(); out_->cancel_all();
        estop_tx_done_ = false; estop_confirmed_ = false;
        sp_sent_ = false; kick_ = true;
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
    else if (mode != HOLD && !config_error_.empty()) r = Refuse::CONFIG;
    else if (drive_ == Drive::ESTOP && mode != HOLD) r = Refuse::ESTOP;
    else if (link_ != Link::UP) r = Refuse::LINK;
    else if (driving(drive_) && mode != HOLD) r = Refuse::BUSY;
    else if (mode == HOLD) {
        if (driving(drive_)) end_drive(Drive::IDLE, true);
        else { purge_drive_requests(); request_hold(false); }
    } else {
        other_mode_asked_ = true; other_mode_ms_ = now_;
        request(kCmdSetMode, 1, float(mode), 1);
    }
    leave();
    return r;
}

void Terminator::tick(uint64_t now) {
    enter(now);                                          // a late tick is noticed here
    last_tick_ms_ = now_; ticked_ = true;
    step();
    leave();
}

void Terminator::check_deadlines() {
    // --- the link (rule 2). Any frame of the autopilot shows it lives; the heartbeat carries mode and
    // arming, so its own age is bounded too.
    if (link_ != Link::DOWN) {
        const uint64_t quiet = age(vs_.rx_ms);
        if (link_ != Link::STALE && (quiet > cfg_.stale_ms || age(vs_.hb_ms) > cfg_.hb_stale_ms)) set_link(Link::STALE);
        if (link_ == Link::STALE && quiet > cfg_.down_ms) set_link(Link::DOWN);
    }
    if (!driving(drive_)) return;
    // --- our own ticks: while we stood still nobody checked anything, and the autopilot heard nothing
    const uint64_t gap = ticked_ ? age(last_tick_ms_) : 0;
    if (gap >= cfg_.cmd_fresh_ms) {
        stop_driving(Drive::IDLE, Ev::CMD_HOLD, true, int32_t(std::min<uint64_t>(gap, 0x7FFFFFFF)), "the connector stood still");
        return;
    }
    if (drive_ == Drive::ENGAGING) {
        if (age(engage_ms_) > cfg_.engage_timeout_ms) stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, vs_.mode == GUIDED);
        return;
    }
    // --- the reports the rules need, whatever else still comes
    if (rc_state() == Refuse::STALE_DATA || ekf_state() == Refuse::STALE_DATA) {
        stop_driving(Drive::IDLE, Ev::DATA_STALE, true);
        return;
    }
    // --- the command (rule 1)
    const uint64_t a = age(have_cmd_ ? cmd_ms_ : active_ms_);
    if (a >= (have_cmd_ ? cfg_.cmd_fresh_ms : cfg_.first_cmd_ms))
        stop_driving(Drive::IDLE, Ev::CMD_HOLD, true, int32_t(a), have_cmd_ ? "no new command" : "no first command");
}

void Terminator::step() {
    kick_ = false;
    if (link_ == Link::SYNC) {
        const Stream* a = stream(mav::Attitude::ID);
        if ((a && a->seen && a->rx_ms >= link_since_) || age(link_since_) > 2000) set_link(Link::UP);
    }
    if (link_ == Link::UP) request_streams(false);       // a missing stream (an autopilot reboot) is asked again
    if (!hb_sent_ || age(last_hb_tx_) >= cfg_.hb_period_ms) {
        mav::Heartbeat hb;
        hb.type = 18; hb.autopilot = kAutopilotInvalid; hb.system_status = 4; hb.mavlink_version = 3;
        tx(hb, Out::CONTROL, kKeyHeartbeat, kNever); last_hb_tx_ = now_; hb_sent_ = true;
    }
    if (zero_while_stale_ && link_ == Link::STALE && age(stale_hold_ms_) >= 1000) {
        stale_hold_ms_ = now_;
        tx_command(kCmdSetMode, 1, float(HOLD), 0, key_of(kCmdSetMode), true, kNever);
    }

    // --- the handshake: GUIDED acknowledged and shown, and everything the engage asked for still true
    if (drive_ == Drive::ENGAGING && guided_acked_ && vs_.mode == GUIDED && vs_.hb_ms >= engage_ms_) {
        const Refuse r = engage_blocked();
        if (r != Refuse::OK) {
            stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, true, int32_t(r), to_string(r));
        } else {
            // commands from before this instant are forgotten: only a new one moves the chair
            drive_ = Drive::ACTIVE; active_ms_ = now_; have_cmd_ = false; owner_ = -1; out_v_ = out_w_ = 0;
            emit(Ev::ENGAGED);
        }
    }
    if (drive_ == Drive::ESTOP && !estop_confirmed_ && link_ != Link::DOWN &&
        (!estop_tx_done_ || age(estop_tx_ms_) >= 500)) {
        // both at once, outside the acknowledged slots, until a heartbeat shows disarmed in HOLD
        estop_tx_done_ = true; estop_tx_ms_ = now_;
        for (const auto& [c, p1, p2] : {std::tuple<uint16_t, float, float>{kCmdArm, 0.0f, kForceMagic},
                                        {kCmdSetMode, 1.0f, float(HOLD)}}) {
            tx_command(c, p1, p2, 0, key_of(c), true, kNever);
        }
    }
    pump_commands();
    kick_ = false;

    // --- the setpoint stream
    if (link_ != Link::DOWN && (!sp_sent_ || age(last_sp_tx_) >= cfg_.setpoint_period_ms)) {
        const float dt = sp_sent_ ? float(std::min<uint64_t>(age(last_sp_tx_), 200)) * 1e-3f : 0.0f;
        last_sp_tx_ = now_; sp_sent_ = true;
        if (drive_ == Drive::ACTIVE && have_cmd_) {
            out_v_ = slew(out_v_, cmd_v_, cfg_.accel_max, cfg_.decel_max, dt);
            out_w_ = slew(out_w_, cmd_w_, cfg_.alpha_max, cfg_.alpha_max, dt);
            send_setpoint(out_v_, out_w_);
        } else if (drive_ == Drive::ACTIVE) {
            send_setpoint(0, 0);                       // engaged, no command yet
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
    h.cmds_refused = cmds_refused_; h.last_cmd_refuse = last_cmd_refuse_; h.config_error = config_error_;
    return h;
}

Ego Terminator::ego(uint64_t now) const {
    const uint64_t n = std::max(now, now_);
    auto fresh = [&](uint64_t t) { return n < t || n - t < 500; };
    Ego g;
    g.valid = link_ == Link::UP && vs_.have_pos && vs_.have_att && fresh(vs_.pos_ms) && fresh(vs_.att_ms) &&
              std::abs(int64_t(int32_t(vs_.pos_boot_ms - vs_.att_boot_ms))) <= 100 && ekf_position_ok();
    if (!g.valid) return g;
    g.x = vs_.e; g.y = vs_.n; g.z = -vs_.d;
    g.heading = std::remainder(kPi / 2 - double(vs_.yaw), 2 * kPi);
    g.speed = vs_.vn * std::cos(vs_.yaw) + vs_.ve * std::sin(vs_.yaw);
    g.yaw_rate = -vs_.yawspeed;
    g.boot_ms = vs_.pos_boot_ms;
    return g;
}

}  // namespace mavcore
