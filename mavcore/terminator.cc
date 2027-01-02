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
struct SendAll : Channel {
    Terminator::SendFn f;
    explicit SendAll(Terminator::SendFn g) : f(std::move(g)) {}
    uint64_t now() override { return 0; }              // the entries' time
    bool current() override { return true; }
    bool unread() override { return false; }
    Put  put(const uint8_t* d, size_t n) override { if (f) f(d, n); return Put::DONE; }
    Put  resume() override { return Put::DONE; }
    void spoil() override {}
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
                 case Refuse::CONFIG: return "CONFIG"; case Refuse::STOPPING: return "STOPPING";
                 case Refuse::TOO_SOON: return "TOO_SOON"; default: return "STALE_DATA"; }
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
        case Ev::RELEASE_NEEDED: return "RELEASE_NEEDED";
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
    own_ch_.reset(ch_);
}

Terminator::Terminator(Config cfg, Channel& ch, EventFn ev)
    : config_error_(mavcore::config_error(cfg)), cfg_(config_error_.empty() ? cfg : Config{}), ch_(&ch), ev_(std::move(ev)) {
    const std::pair<uint32_t, float> s[] = {
        {mav::Attitude::ID, cfg_.hz_attitude}, {mav::LocalPositionNed::ID, cfg_.hz_local_pos},
        {mav::GlobalPositionInt::ID, cfg_.hz_global_pos}, {mav::GpsRawInt::ID, cfg_.hz_gps},
        {mav::EkfStatusReport::ID, cfg_.hz_ekf}, {mav::SysStatus::ID, cfg_.hz_sys},
        {mav::BatteryStatus::ID, cfg_.hz_battery}, {mav::RcChannels::ID, cfg_.hz_rc},
        {mav::ServoOutputRaw::ID, cfg_.hz_servo}};
    parser_.expect(cfg_.vehicle_sysid, kCompAutopilot);
    for (const auto& [id, hz] : s) if (hz > 0) streams_.push_back({id, hz, 0, 0, false, false, 0});
}

// ---- entry bookkeeping: the monotone clock and the deferred events -------------------------------
void Terminator::enter(uint64_t now) {
    if (now > now_) now_ = now;
    ++depth_;
    check_deadlines();                                 // before the entry's own data, also in a callback: it may have taken long
}
void Terminator::leave() {
    if (depth_ > 1) { --depth_; return; }              // called back: the outermost entry goes on
    for (int round = 0; round < 16; ++round) {
        while (!evq_.empty()) {
            std::vector<Event> q; q.swap(evq_);
            if (ev_) for (const auto& e : q) ev_(e);   // may call back in, and may take its time
        }
        if (!all_ && !stop_due()) break;
        const bool all = all_; all_ = false;
        dispatch(all);
        if (evq_.empty()) break;                       // else it found something out: tell, and look again
    }
    --depth_;
}
void Terminator::emit(Ev k, uint32_t code, int32_t value, std::string text) {
    evq_.push_back(Event{k, code, value, std::move(text)});
}

// ---- the one writer -------------------------------------------------------------------------------
template <class M>
void Terminator::build(Frame::What what, const M& m) {
    out_ = Frame{}; out_.what = what;
    out_.n = mav::encode_msg(cfg_.sysid, cfg_.compid, tx_seq_, m, out_.buf);
}

// To the autopilot of the configuration, whether we hear it or not: a link can fail in one direction.
void Terminator::build_command(Frame::What what, uint16_t cmd, float p1, float p2, uint8_t confirmation) {
    mav::CommandLong m;
    m.target_system = cfg_.vehicle_sysid; m.target_component = kCompAutopilot;
    m.command = cmd; m.confirmation = confirmation; m.param1 = p1; m.param2 = p2;
    build(what, m);
}

// The controller's clock at made_ms, for it judges the age with its own. A report was stamped before we read it: that
// makes the result older than the truth, never younger. 0: no report of the last second, so no date; nothing moves then.
uint32_t Terminator::date(uint64_t made_ms) const {
    for (const Echo& e : echoes_) {
        if (age(e.read_ms) >= cfg_.echo_ms) continue;
        const uint32_t t = e.ahead + uint32_t(made_ms);
        return t ? t : 1;                              // 0 is no date
    }
    return 0;
}

// The first is the best, then the ones that are the best when those before are too old.
void Terminator::echo(uint32_t stamp) {
    if (!echoes_.empty() && int32_t(stamp - echo_last_) < 0) echoes_.clear();     // another clock: the controller started again
    echo_last_ = stamp;
    const Echo e{stamp - uint32_t(rx_now_), rx_now_};
    while (!echoes_.empty() && int32_t(e.ahead - echoes_.back().ahead) >= 0) echoes_.pop_back();
    while (!echoes_.empty() && age(echoes_.front().read_ms) >= cfg_.echo_ms) echoes_.pop_front();
    echoes_.push_back(e);
}

// time_boot_ms is when the COMMAND was made (README, "The date in a setpoint"), never when it is sent. 0 means undated.
void Terminator::build_setpoint(Frame::What what, float v, float omega, uint64_t made_ms) {
    mav::SetPositionTargetLocalNed m;
    m.time_boot_ms = date(made_ms);
    m.target_system = cfg_.vehicle_sysid; m.target_component = kCompAutopilot;
    m.coordinate_frame = kFrameBodyNed; m.type_mask = kMaskVelYawRate;
    m.vx = v; m.yaw_rate = -omega;              // MAVLink yaw rate is + clockwise (NED)
    build(what, m);
    out_.v = v; out_.w = omega; out_.expires = now_ + cfg_.setpoint_ttl_ms;
}

void Terminator::look() {
    now_ = std::max(now_, ch_->now());
    check_deadlines(); check_requests();
}

// Rule 8: this alone lets a write() happen, whatever the frame and whichever piece of it.
Terminator::Go Terminator::judge() {
    const bool news = ch_->unread();
    look();
    if (out_.spoilt) return Go::YES;                   // it only has to end
    if (!wanted()) return Go::NO;
    // What has been received may forbid motion or an arm. It never holds up a stop, nor what is in a stop's way: no
    // motion, arm or mode is wanted any more while one stands, so that is a harmless rest.
    return news && !stop_due() ? Go::WAIT : Go::YES;
}

void Terminator::dispatch(bool all) {
    for (int i = 0; i < 2000; ++i) {                   // bounded; a frame has at most 280 pieces
        look();
        if (!ch_->current()) return;
        if (out_.what == Frame::NONE && !next(all)) return;
        const Go go = judge();
        if (go != Go::YES && !out_begun_) out_.what = Frame::NONE;
        if (go == Go::WAIT) return;
        if (go == Go::NO) {
            if (!out_begun_) continue;                 // time has passed since next(): something else is right now
            ch_->spoil(); out_.spoilt = true; ++withdrawn_;      // the receiver needs its end, but not a valid one
        }
        const Put p = out_begun_ ? ch_->resume() : ch_->put(out_.buf, out_.n);
        if (!out_begun_ && (p == Put::DONE || p == Put::BEGUN)) begun();
        if (p == Put::DONE) finished();
        else if (p == Put::REFUSED) refused();
        else if (p != Put::BEGUN) {                    // interrupted, no room, or no connection: decided anew, now or next time
            if (!out_begun_) out_.what = Frame::NONE;
            if (p != Put::AGAIN) return;
        }
    }
}

bool Terminator::next(bool all) {
    // 1. the stops: one that has not left on this connection first, in their order; else the one that waits longest
    size_t best = kStops;
    for (size_t i = 0; i < kStops; ++i) {
        const Stop& s = stops_[i];
        if (!may_send(i) || now_ < s.due) continue;
        if (best == kStops) { best = i; continue; }
        const Stop& b = stops_[best];
        if (b.tries > 0 && (s.tries == 0 || s.sent_ms < b.sent_ms)) best = i;
    }
    if (best != kStops) {
        const uint8_t c = uint8_t(std::min<uint32_t>(stops_[best].tries, 255));
        if (best == kHold) build_command(Frame::STOP, kCmdSetMode, 1, float(HOLD), c);
        else build_command(Frame::STOP, kCmdArm, 0, best == kForce ? kForceMagic : 0.0f, best == kForce ? 0 : c);
        out_.stop = best;
        return true;
    }
    if (zero_due()) { build_setpoint(Frame::ZERO, 0, 0, now_); return true; }
    if (!all) return false;
    // 2. the heartbeat
    if ((!hb_sent_ || age(last_hb_tx_) >= cfg_.hb_period_ms) && now_ >= hb_not_before_) {
        mav::Heartbeat hb;
        hb.type = 18; hb.autopilot = kAutopilotInvalid; hb.system_status = 4; hb.mavlink_version = 3;
        build(Frame::HEARTBEAT, hb);
        return true;
    }
    // 3. requests. The ACKs of the stream requests are alike: one at a time, or an answer counts for the wrong stream
    if (link_ != Link::DOWN) {
        bool interval_out = false;
        for (const Slot& s : slots_) interval_out |= s.command == kCmdMsgInterval && s.sent;
        for (const Slot& s : slots_) {
            if (s.sent || now_ < s.not_before || (s.command == kCmdMsgInterval && interval_out)) continue;
            build_command(Frame::REQUEST, s.command, s.p1, s.p2, s.tries);
            out_.id = s.id;
            return true;
        }
    }
    // 4. the setpoint
    if (drive_ != Drive::ACTIVE || (sp_sent_ && age(last_sp_tx_) < cfg_.setpoint_period_ms)) return ask_clock();
    float v = 0, w = 0;                                // engaged, no command yet
    if (have_cmd_) {
        const float dt = sp_sent_ ? float(std::min<uint64_t>(age(last_sp_tx_), 200)) * 1e-3f : 0.0f;
        v = slew(out_v_, cmd_v_, cfg_.accel_max, cfg_.decel_max, dt);
        w = slew(out_w_, cmd_w_, cfg_.alpha_max, cfg_.alpha_max, dt);
    }
    build_setpoint(Frame::SETPOINT, v, w, have_cmd_ ? cmd_ms_ : now_);
    if (have_cmd_) out_.expires = std::min(out_.expires, cmd_ms_ + cfg_.cmd_fresh_ms);
    out_.id = drive_id_;
    return true;
}

// 5. a question for the controller's clock: no rule here depends on the answer
bool Terminator::ask_clock() {
    if (!cfg_.timesync || link_ == Link::DOWN || !clock_.due(now_)) return false;
    mav::Timesync m;
    m.ts1 = clock_.ask(now_);
    build(Frame::CLOCK, m);
    return true;
}

bool Terminator::wanted() const {
    switch (out_.what) {
        case Frame::STOP: return may_send(out_.stop);
        case Frame::ZERO: return now_ < out_.expires && zero_wanted();
        case Frame::REQUEST: for (const Slot& s : slots_) if (s.id == out_.id) return true; return false;
        case Frame::SETPOINT: return now_ < out_.expires && drive_ == Drive::ACTIVE && out_.id == drive_id_;
        default: return true;                          // a heartbeat says that we are there, and we are
    }
}

void Terminator::begun() {
    out_begun_ = true;
    ++tx_seq_; ++tx_frames_;
    if (out_.what == Frame::HEARTBEAT) { last_hb_tx_ = now_; hb_sent_ = true; }
    if (out_.what == Frame::SETPOINT || out_.what == Frame::ZERO) {
        ++setpoints_; last_sp_tx_ = now_; sp_sent_ = true; out_v_ = out_.v; out_w_ = out_.w;
    }
}

void Terminator::finished() {
    now_ = std::max(now_, ch_->now());                 // it left now, not when it was decided
    if (!out_.spoilt && out_.what == Frame::STOP) {
        Stop& s = stops_[out_.stop];
        s.sent_ms = now_; s.acked = false;
        if (s.tries++ == 0) s.first_ms = now_;
        s.due = now_ + (s.tries < cfg_.ack_tries ? cfg_.ack_timeout_ms : cfg_.stop_slow_ms);
        (out_.stop == kHold ? mode_sent_ : arm_sent_) = true;
    } else if (!out_.spoilt && out_.what == Frame::REQUEST) {
        for (Slot& s : slots_) {
            if (s.id != out_.id) continue;
            s.sent = true; s.sent_ms = s.left_ms = now_; ++s.tries;
            if (s.command == kCmdArm) arm_sent_ = true;
            if (s.command == kCmdSetMode) mode_sent_ = true;
            if (s.command == kCmdSetMode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING) { guided_out_ = true; guided_out_ms_ = now_; }
        }
    }
    out_.what = Frame::NONE; out_begun_ = false;
}

void Terminator::refused() {                           // by the kernel: not sent, and not tried at every tick
    const uint64_t again = now_ + 100;
    if (out_.what == Frame::STOP) stops_[out_.stop].due = again;
    else if (out_.what == Frame::HEARTBEAT) hb_not_before_ = again;
    else if (out_.what == Frame::REQUEST) {
        bool interval = false;
        for (Slot& s : slots_) if (s.id == out_.id) { s.not_before = again; interval = s.command == kCmdMsgInterval; }
        if (interval) for (Slot& s : slots_) if (s.command == kCmdMsgInterval) s.not_before = again;
    } else if (out_.what != Frame::CLOCK) { last_sp_tx_ = now_; sp_sent_ = true; }      // CLOCK: ask() waits by itself
    out_.what = Frame::NONE;
}

// ---- stops ---------------------------------------------------------------------------------------------
void Terminator::require(size_t i) {
    Stop& s = stops_[i];
    if (s.want || (i == kDisarm && stops_[kForce].want)) return;       // it stands already, or a stronger one does
    s = Stop{}; s.want = true; s.since = s.due = now_;
    // Bytes carry the time they were read. What they make us ask for ourselves comes before the rest of them; what is
    // asked for from outside comes after everything read by now.
    s.heard_from = in_feed_ ? rx_now_ : in_bytes_ ? now_ : now_ + 1;
}
bool Terminator::stopping() const { return std::any_of(stops_, stops_ + kStops, [](const Stop& s) { return s.want; }); }

// It stands until a heartbeat shows the effect, but it is not sent into silence without end. The controller brakes by
// itself when the setpoints end, so after a while another HOLD stops nothing any more; but one that still arrives
// takes MANUAL from a passenger who drives. After stop_unheard_ms without a heartbeat the next one decides.
bool Terminator::may_send(size_t i) const {
    const Stop& s = stops_[i];
    if (!s.want || s.shown) return false;
    return i == kForce ? may_force() : age(std::max(s.since, vs_.hb_ms)) < cfg_.stop_unheard_ms;
}

// A forced disarm must not reach a chair that a person has taken since it was asked for. For stop_unheard_ms from the
// request it acts whatever the mode is. After that, and on every later connection, the newest heartbeat of this
// connection decides, for one heartbeat period.
bool Terminator::may_force() const {
    const Stop& s = stops_[kForce];
    const bool early = age(s.since) < cfg_.stop_unheard_ms;
    if (early && !s.moved) return true;
    if (heard_) return vs_.mode != MANUAL && (early || age(vs_.hb_ms) < cfg_.hb_period_ms);
    return early && age(conn_ms_) >= cfg_.hb_period_ms;          // nothing to hear: the link may fail in one direction
}

bool Terminator::stop_due() const {
    if (out_.what == Frame::STOP || out_.what == Frame::ZERO) return true;               // the rest of one
    for (size_t i = 0; i < kStops; ++i) if (may_send(i) && now_ >= stops_[i].due) return true;
    return zero_due();
}
bool Terminator::stop_waits() const {
    if (out_.what == Frame::STOP) return true;
    for (size_t i = 0; i < kStops; ++i) if (may_send(i) && stops_[i].tries == 0) return true;
    return false;
}

// A zero stops the vehicle at once, HOLD or not. But each one also restarts the time after which the controller
// brakes by itself: so none any more once HOLD has been out for one retry and nothing shows that it was heard.
bool Terminator::zero_due() const {
    return zero_wanted() && !(sp_sent_ && age(last_sp_tx_) < cfg_.setpoint_period_ms);
}
bool Terminator::zero_wanted() const {
    const Stop& h = stops_[kHold];
    if (!h.want || h.shown) return false;
    return age(h.tries > 0 ? h.first_ms : h.since) < cfg_.ack_timeout_ms;
}

// Only a heartbeat of this connection that was read after the stop had left says anything about it.
void Terminator::stop_evidence() {
    if (!ch_->current()) return;
    for (Stop& s : stops_)                             // the mode when it was asked for was this one, only we did not know yet
        if (s.want && rx_now_ < s.heard_from && !s.driving) s.from = vs_.mode;
    auto shown = [&](size_t i) {
        const Stop& s = stops_[i];
        if (!s.want || rx_now_ < s.heard_from) return false;
        // A person has taken the chair: MANUAL, which is also what the controller shows while the joystick drives. The
        // HOLD is answered, left or not. Was the mode MANUAL when it was asked for, only an accepted HOLD in between
        // tells a person's new choice from a HOLD that got lost.
        if (i == kHold && vs_.mode == MANUAL && (s.from != MANUAL || s.acked)) return true;
        // The same for an ordinary disarm. Asked for in MANUAL it is sent, once: the person who drives keeps the chair.
        // Only a forced one goes on.
        if (i == kDisarm && vs_.mode == MANUAL && s.from != MANUAL) return true;
        if (s.tries == 0 || rx_now_ <= s.sent_ms) return false;
        if (i == kDisarm && vs_.mode == MANUAL) return true;
        if (i != kHold) return !vs_.armed;
        // A HOLD that is to end GUIDED is also done if the mode is a third one: someone else chose it, and another
        // HOLD would take it from him.
        return vs_.mode == HOLD || (!s.strict && vs_.mode != GUIDED && vs_.mode != s.from);
    };
    Stop& f = stops_[kForce];
    if (vs_.mode != MANUAL) f.told = false;
    else if (f.want && !f.told && !may_force()) {                        // the operator must know that it is not sent
        f.told = true;
        emit(Ev::ACK_TIMEOUT, kCmdArm, int32_t(f.tries), "forced disarm not sent: a person drives in MANUAL");
    }
    const bool estop = f.want, both = shown(kForce) && shown(kHold);
    for (size_t i = 0; i < kStops; ++i) {
        Stop& s = stops_[i];
        const bool here = shown(i);
        if (here && i == kDisarm && vs_.armed) {                        // the operator must know that it did not happen
            ++ack_timeouts_;
            emit(Ev::ACK_TIMEOUT, kCmdArm, int32_t(s.tries), "still armed: a person drives in MANUAL");
        }
        if (here && (!estop || both)) { s = Stop{}; continue; }
        if (i != kForce && s.from == MANUAL) s.from = vs_.mode;
        s.shown = here; s.taken = here && i == kHold && vs_.mode == MANUAL;     // an e-stop: both, in one heartbeat
        if (!here && s.acked) { s.acked = false; s.due = now_; }        // that ACK was another command's
    }
    if (estop && both) estop_confirmed_ = true;
}

void Terminator::late_stops() {
    for (size_t i = 0; i < kStops; ++i) {
        Stop& s = stops_[i];
        if (!s.want || s.said || s.shown || s.tries < cfg_.ack_tries || age(s.sent_ms) < cfg_.ack_timeout_ms) continue;
        s.said = true; ++ack_timeouts_;
        emit(Ev::ACK_TIMEOUT, i == kHold ? kCmdSetMode : kCmdArm, int32_t(s.tries), "still trying");
    }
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
    const bool nested = in_bytes_;
    in_bytes_ = depth_ == 0 || nested;
    enter(now);
    if (!in_feed_) rx_now_ = std::min(now, now_);
    if (in_feed_) {
        rx_defer_.insert(rx_defer_.end(), data, data + n);        // fed from inside the parser's callback
    } else {
        in_feed_ = true;
        parse(data, n);
        while (!rx_defer_.empty()) {
            std::vector<uint8_t> d; d.swap(rx_defer_);
            parse(d.data(), d.size());
        }
        in_feed_ = false;
    }
    in_bytes_ = nested;
    leave();
}

// A frame is dated by the bytes that completed it, also if it could only be read later, behind the beginning of
// another one that never ended.
void Terminator::parse(const uint8_t* data, size_t n) {
    const uint64_t t = rx_now_;
    if (n) marks_.push_back({parser_.head() + parser_.pending() + n, t});
    auto on = [&](const mav::Frame& f) {
        size_t i = 0; while (i + 1 < marks_.size() && marks_[i].end < parser_.frame_end()) ++i;
        rx_now_ = marks_.empty() ? t : marks_[i].ms;
        handle(f);
    };
    if (n) parser_.feed(data, n, on); else parser_.give_up(on);
    size_t k = 0; while (k < marks_.size() && marks_[k].end <= parser_.head()) ++k;
    marks_.erase(marks_.begin(), marks_.begin() + long(k));
    rx_now_ = t;
}

// marks_[0] is when the first byte that still waits was read.
void Terminator::check_partial() {
    if (in_feed_) return;
    in_feed_ = true;
    while (parser_.pending() && !marks_.empty() && age(marks_[0].ms) >= cfg_.partial_ms) parse(nullptr, 0);
    in_feed_ = false;
}

void Terminator::disconnected(uint64_t now) {
    enter(now);
    lost();                                              // samples, requests, unsent frames
    parser_.reset(); marks_.clear(); rx_defer_.clear();
    conn_ms_ = now_; heard_ = false;
    hb_sent_ = sp_sent_ = false; hb_not_before_ = 0;     // the new connection hears from us at once
    out_.what = Frame::NONE; out_begun_ = false; arm_sent_ = mode_sent_ = false;
    for (Stop& s : stops_) {                             // and gets every stop that nobody has confirmed
        s.tries = 0; s.first_ms = s.sent_ms = 0; s.due = now_; s.acked = s.said = false; s.shown = s.taken; s.moved = true;
    }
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
    vs_ = v; echoes_.clear(); stick_.forget(); stands_.forget();
    for (auto& s : streams_) { s.seen = false; s.requested = false; s.asks = 0; }
}

// The autopilot's own clock orders its samples; the difference is signed, so its wrap after 49 days is no step
// back. A small step back is a late frame. A large one: another boot, and what we knew is of the one before.
bool Terminator::newer(bool have, uint32_t last, uint32_t boot) {
    const int32_t d = int32_t(boot - last);
    if (!have || d > 0) return true;                     // the same time again is the same sample: it does not get younger
    if (d < -kReorderMs) lost();
    return false;
}

void Terminator::clear_slots() {
    for (const auto& s : slots_) withdraw(s, Refuse::LINK, "the link is down");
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
            // rule 2: stop driving; nothing resumes by itself. The autopilot may still hear us
            if (driving(drive_)) { end_drive(Drive::IDLE, true); last_reason_ = Ev::LINK_STALE; }
            else purge_drive_requests(Refuse::LINK, "the link is stale");
            break;
        case Link::DOWN:
            emit(Ev::LINK_DOWN);
            clear_slots(); forget_vehicle();             // the stops stay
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
        vs_.hb_ms = vs_.rx_ms = rx_now_; ++vs_.hb_count; vs_.have_hb = heard_ = true;
        if (mode_changed) emit(Ev::MODE, vs_.mode, 0, mode_name(vs_.mode));
        if (armed_changed) emit(armed ? Ev::ARMED : Ev::DISARMED);
        // The link is back when a heartbeat is fresh by its own time. After a pause the queue holds old ones: what they
        // say counts, but each would open the link for a moment, until the next look at the clock. Half the limit, so
        // that one just inside it does not do the same.
        if (link_ == Link::DOWN || link_ == Link::STALE) {
            if (std::max(now_, ch_->now()) - rx_now_ <= cfg_.stale_ms / 2) set_link(Link::SYNC);
            else if (link_ == Link::DOWN) vs_.vsysid = vs_.vcompid = 0;      // still down: telemetry does not count yet
        }
        // rule 4, on receipt: a later heartbeat, even of the same batch, does not undo a takeover
        if (driving(drive_)) {
            const bool guided = vs_.mode == GUIDED;
            const bool granted = drive_ != Drive::ENGAGING || guided_acked_ || guided_seen_;
            if (!vs_.armed) stop_driving(Drive::YIELDED, Ev::YIELD_DISARMED, false);
            else if (!guided && (granted || vs_.mode != HOLD)) stop_driving(Drive::YIELDED, Ev::YIELD_MODE, false);
            else if (drive_ == Drive::ACTIVE && vs_.system_status >= kStatusCritical)
                stop_driving(Drive::IDLE, Ev::CONDITION_LOST, true, int32_t(Refuse::FAILSAFE), "the autopilot is in a failsafe");
            else if (guided) guided_seen_ |= guided_out_ && rx_now_ >= guided_out_ms_;
        } else if (vs_.mode == GUIDED && rx_now_ < undo_guided_until_ms_) {
            undo_guided_until_ms_ = 0;                                 // our GUIDED came through after its engage had ended
            require_hold();
        }
        stop_evidence();
        return;
    }
    if (vs_.vsysid == 0 || f.sysid != vs_.vsysid || f.compid != vs_.vcompid) return;
    vs_.rx_ms = rx_now_;
    if (Stream* s = stream(f.msgid)) { s->rx_ms = rx_now_; s->seen = true; s->asks = 0; }
    switch (f.msgid) {
        case mav::Attitude::ID: {
            const auto m = mav::Attitude::unpack(f.payload);
            if (!std::isfinite(m.roll + m.pitch + m.yaw + m.rollspeed + m.pitchspeed + m.yawspeed)) break;
            echo(m.time_boot_ms);
            clock_.stamp(m.time_boot_ms, rx_now_);
            if (!newer(vs_.have_att, vs_.att_boot_ms, m.time_boot_ms)) break;
            vs_.have_att = true; vs_.att_boot_ms = m.time_boot_ms; vs_.att_ms = rx_now_;
            vs_.roll = m.roll; vs_.pitch = m.pitch; vs_.yaw = m.yaw;
            vs_.rollspeed = m.rollspeed; vs_.pitchspeed = m.pitchspeed; vs_.yawspeed = m.yawspeed;
            break; }
        case mav::LocalPositionNed::ID: {
            const auto m = mav::LocalPositionNed::unpack(f.payload);
            if (!std::isfinite(m.x + m.y + m.z + m.vx + m.vy + m.vz)) break;
            clock_.stamp(m.time_boot_ms, rx_now_);
            if (!newer(vs_.have_pos, vs_.pos_boot_ms, m.time_boot_ms)) break;
            vs_.have_pos = true; vs_.pos_boot_ms = m.time_boot_ms; vs_.pos_ms = rx_now_;
            vs_.n = m.x; vs_.e = m.y; vs_.d = m.z; vs_.vn = m.vx; vs_.ve = m.vy; vs_.vd = m.vz;
            break; }
        case mav::NamedValueInt::ID: {
            const auto m = mav::NamedValueInt::unpack(f.payload);
            (void)stands_.take(m, rx_now_);
            if (stick_.take(m, rx_now_)) {
                clock_.stamp(m.time_boot_ms, rx_now_);
                set_brake(stick_.at(rx_now_)->brake);        // 20 times a second: also known when this process has started after the text
            }
            break; }
        case mav::Timesync::ID: {
            const auto m = mav::Timesync::unpack(f.payload);
            clock_.answer(m.tc1, m.ts1, rx_now_);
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
            auto it = std::find_if(slots_.begin(), slots_.end(), [&](const Slot& x) { return x.command == m.command && x.sent && rx_now_ >= x.left_ms; });
            if (m.result == 5) {                                        // IN_PROGRESS: the answer is still to come
                if (it != slots_.end() && age(it->asked_ms) < cfg_.engage_timeout_ms) it->sent_ms = now_;
                break;
            }
            // An ACK names only the command number, and what has not left cannot have been answered.
            if ((m.command == kCmdArm && !arm_sent_) || (m.command == kCmdSetMode && !mode_sent_)) break;
            if (it != slots_.end()) {
                const bool mode = it->command == kCmdSetMode, guided = mode && it->p2 == float(GUIDED);
                slots_.erase(it);
                if (mode && m.result != 0) quiet_until_ms_ = now_ + cfg_.refused_quiet_ms;
                if (guided && drive_ == Drive::ENGAGING) {
                    if (m.result == 0) guided_acked_ = true;
                    else {
                        const bool brake = vs_.brake == Brake::SET;
                        stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, false, 0, brake ? "refused: the parking brake is set" : "refused by the controller");
                        if (brake) release_needed();
                        undo_guided_until_ms_ = now_ + cfg_.engage_timeout_ms;       // if that was not this GUIDED's answer
                    }
                }
            } else if (m.result == 0) {
                // a stop is done when a heartbeat shows it, not when an ACK says so: that only puts the retry off
                Stop& x = m.command == kCmdSetMode ? stops_[kHold] : stops_[stops_[kForce].want ? kForce : kDisarm];
                if (m.command != kCmdMsgInterval && x.want && x.tries > 0 && rx_now_ >= x.sent_ms) { x.acked = true; x.due = std::max(x.due, now_ + 1100); }
            }
            if (m.command == kCmdArm || m.command == kCmdSetMode || (m.command == kCmdMsgInterval && m.result != 0))
                emit(Ev::ACK, m.command, m.result);
            break; }
        case mav::Statustext::ID: {
            const auto m = mav::Statustext::unpack(f.payload);
            std::string t(m.text.data(), strnlen(m.text.data(), m.text.size()));
            const bool set = t.rfind("Parking brake ON", 0) == 0 || t.rfind("Parking brake set", 0) == 0;
            const bool released = t.rfind("Parking brake released", 0) == 0;
            emit(Ev::STATUSTEXT, 0, m.severity, std::move(t));
            if (set || released) set_brake(set);
            break; }
        default: break;
    }
}

void Terminator::set_brake(bool set) {
    const bool news = set && vs_.brake != Brake::SET;
    vs_.brake = set ? Brake::SET : Brake::RELEASED;
    if (news) release_needed();
}

void Terminator::release_needed() {
    emit(Ev::RELEASE_NEEDED, 0, 0, "use the release switch, then engage within 30 s");
}

// ---- requests to the autopilot: one slot per key ---------------------------------------------------
void Terminator::request(uint16_t cmd, float p1, float p2, uint8_t tries, uint32_t key2) {
    const Slot s{cmd, key2, p1, p2, tries, ++slot_ids_, now_};
    for (auto& o : slots_) {
        if (o.command != cmd || o.key2 != key2) continue;
        withdraw(o, Refuse::BUSY, "superseded");
        o = s;
        return;
    }
    if (cmd == kCmdMsgInterval) slots_.push_back(s);
    else slots_.insert(slots_.begin(), s);            // arm / mode go out before the stream requests
}

void Terminator::require_hold(bool strict) {
    Stop& s = stops_[kHold];
    if (!s.want) { require(kHold); s.driving = driving(drive_); s.from = s.driving ? uint32_t(GUIDED) : vs_.mode; }
    s.strict |= strict;
}

void Terminator::withdraw(const Slot& s, Refuse why, const char* text) {
    if (s.command == kCmdMsgInterval || s.tries > 0) return;
    ++withdrawn_;
    emit(Ev::WITHDRAWN, s.command, int32_t(why), text);
}

void Terminator::purge_drive_requests(Refuse why, const char* text) {
    for (auto it = slots_.begin(); it != slots_.end();) {
        if (it->command == kCmdMsgInterval) { ++it; continue; }
        withdraw(*it, why, text);
        it = slots_.erase(it);
    }
}

// An arm or a mode is asked for under conditions, and waits for the pump or for room in the channel. As long
// as it has not left, the conditions must hold; and what waits too long is not sent late.
void Terminator::check_requests() {
    for (size_t i = 0; i < slots_.size();) {
        const Slot s = slots_[i];
        if (s.command == kCmdMsgInterval || s.sent) { ++i; continue; }
        const bool guided_engage = s.command == kCmdSetMode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING;
        Refuse r = s.command == kCmdArm ? arm_blocked() : guided_engage ? engage_blocked()
                   : link_ != Link::UP  ? Refuse::LINK  : stopping() ? Refuse::STOPPING : Refuse::OK;
        if (r == Refuse::OK && age(s.asked_ms) >= cfg_.ack_timeout_ms) r = Refuse::BUSY;      // no room in the channel
        if (r == Refuse::OK) { ++i; continue; }
        withdraw(s, r, to_string(r));
        slots_.erase(slots_.begin() + long(i));
        if (guided_engage) stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, false, int32_t(r), std::string("not sent: ") + to_string(r));
        i = 0;                                         // the slots may have changed
    }
}

// Shown by a heartbeat that came after the request had left.
bool Terminator::effect_seen(const Slot& s) const {
    if (!s.sent) return false;
    if (s.command == kCmdMsgInterval) {
        for (const auto& x : streams_) if (x.id == s.key2) return x.seen && x.rx_ms >= s.sent_ms;
        return false;
    }
    if (vs_.hb_ms <= s.left_ms) return false;
    return s.command == kCmdArm ? vs_.armed : vs_.mode == uint32_t(s.p2);
}

void Terminator::check_answers() {
    for (size_t i = 0; i < slots_.size();) {
        Slot& s = slots_[i];
        if (!s.sent || age(s.sent_ms) < cfg_.ack_timeout_ms) { ++i; continue; }
        // unanswered. Is it already true (the answer was lost)? Then it is done, not repeated.
        const bool guided = s.command == kCmdSetMode && s.p2 == float(GUIDED) && drive_ == Drive::ENGAGING;
        if (effect_seen(s)) {
            if (guided) guided_acked_ = true;
        } else if (s.tries < s.max_tries) {
            s.sent = false; ++i; continue;             // again
        } else if (guided) {
            ++i; continue;                             // kept, not sent again, until the engage ends: the heartbeat may still show it
        } else {
            ++ack_timeouts_;
            emit(Ev::ACK_TIMEOUT, s.command);
        }
        slots_.erase(slots_.begin() + long(i));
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

bool Terminator::guided_unsettled() const {
    if (drive_ != Drive::ENGAGING || guided_seen_) return false;       // an ACK may be that of an earlier mode
    return guided_out_;
}

void Terminator::end_drive(Drive to, bool hold) {
    if (hold) require_hold();                                          // a person's MANUAL answers it, and may be older than our GUIDED
    if (guided_unsettled()) undo_guided_until_ms_ = now_ + cfg_.engage_timeout_ms;
    drive_ = to; ++drive_id_; out_v_ = out_w_ = 0; have_cmd_ = false; owner_ = -1; guided_acked_ = guided_seen_ = false;
    sp_sent_ = false;                                                  // the first zero at once
    purge_drive_requests();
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
    enter(std::max(now, ch_->now()));                                  // a new command must not hide that it comes too late
    const CmdRefuse r = take(0, c.v, c.omega, c.ts_ms, c.seq, CmdRefuse::OK, "drive command");
    leave();
    return r;
}

CmdRefuse Terminator::set_cmd(const SteerCmd& c, uint64_t now) {
    enter(std::max(now, ch_->now()));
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
    if (stopping()) return Refuse::STOPPING;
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
    if (stopping()) return Refuse::STOPPING;
    // HOLD: any other mode is someone else's. GUIDED: only once we got it, at activation
    const bool ours = drive_ == Drive::ENGAGING && guided_acked_ && vs_.mode == GUIDED;
    // or the rider's: after a ride ahead he let go of the button and the stick, and the controller went to GUIDED by itself
    const StickWord* hand = stick_.at(now_);
    const bool rider = vs_.mode == GUIDED && hand && hand->driver == StickWord::SELF && !hand->brake;
    if (vs_.mode != HOLD && !ours && !rider) return Refuse::MODE;
    if (other_mode_asked_ && vs_.hb_ms <= other_mode_ms_) return Refuse::MODE;
    if (!vs_.armed) return Refuse::NOT_ARMED;
    if (vs_.system_status >= kStatusCritical) return Refuse::FAILSAFE;
    if (!datable()) return Refuse::STALE_DATA;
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
    if (link_ == Link::DOWN) r = Refuse::LINK;
    else if (!stops_[kDisarm].want) { require(kDisarm); stops_[kDisarm].from = vs_.mode; }
    leave();
    return r;
}

Refuse Terminator::engage(uint64_t now) {
    enter(now);
    const Refuse r = !config_error_.empty() ? Refuse::CONFIG
                   : drive_ == Drive::ESTOP ? Refuse::ESTOP : link_ != Link::UP ? Refuse::LINK
                   : drive_ != Drive::IDLE  ? Refuse::BUSY  : now_ < quiet_until_ms_ ? Refuse::TOO_SOON
                   : engage_blocked();                                 // YIELDED: release() first
    if (r == Refuse::OK) {
        drive_ = Drive::ENGAGING; engage_ms_ = now_; guided_acked_ = guided_seen_ = false;
        have_cmd_ = false; owner_ = -1; out_v_ = out_w_ = 0; guided_out_ = false;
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
    // One that is going on needs no second. One that only stands, because its time is over, does.
    if (drive_ != Drive::ESTOP || estop_confirmed_ || age(stops_[kForce].since) >= cfg_.stop_unheard_ms) {
        emit(Ev::ESTOP);
        end_drive(Drive::ESTOP, false); last_reason_ = Ev::ESTOP;
        estop_confirmed_ = false;
        for (const auto& s : slots_) withdraw(s, Refuse::ESTOP, "e-stop");
        slots_.clear();
        for (Stop& s : stops_) s = Stop{};
        require(kForce); require_hold(true);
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
    else if (stopping() && mode != HOLD) r = Refuse::STOPPING;
    else if (now_ < quiet_until_ms_ && mode != HOLD) r = Refuse::TOO_SOON;
    else if (mode == HOLD) {
        if (driving(drive_)) end_drive(Drive::IDLE, true);
        else { purge_drive_requests(); require_hold(); }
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
    check_partial(); step(); all_ = true;
    leave();
}

void Terminator::poll(uint64_t now) { enter(now); leave(); }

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
    if (!datable()) {
        stop_driving(Drive::IDLE, Ev::DATA_STALE, true, 0, "no ATTITUDE to date the setpoints with");
        return;
    }
    // --- the command (rule 1)
    const uint64_t a = age(have_cmd_ ? cmd_ms_ : active_ms_);
    if (a >= (have_cmd_ ? cfg_.cmd_fresh_ms : cfg_.first_cmd_ms))
        stop_driving(Drive::IDLE, Ev::CMD_HOLD, true, int32_t(a), have_cmd_ ? "no new command" : "no first command");
}

void Terminator::step() {
    if (link_ == Link::SYNC) {
        const Stream* a = stream(mav::Attitude::ID);
        if ((a && a->seen && a->rx_ms >= link_since_) || age(link_since_) > 2000) set_link(Link::UP);
    }
    if (link_ == Link::UP) request_streams(false);       // a missing stream (an autopilot reboot) is asked again
    // --- the handshake: GUIDED acknowledged and shown, and everything the engage asked for still true
    if (drive_ == Drive::ENGAGING && guided_acked_ && vs_.mode == GUIDED && vs_.hb_ms >= engage_ms_) {
        const Refuse r = engage_blocked();
        if (r != Refuse::OK) {
            stop_driving(Drive::IDLE, Ev::ENGAGE_FAILED, true, int32_t(r), to_string(r));
        } else {
            // commands from before this instant are forgotten: only a new one moves the chair
            drive_ = Drive::ACTIVE; undo_guided_until_ms_ = 0; active_ms_ = now_; have_cmd_ = false; owner_ = -1; out_v_ = out_w_ = 0; ++drive_id_;
            if (vs_.brake == Brake::SET) vs_.brake = Brake::RELEASED;  // its text got lost
            emit(Ev::ENGAGED);
        }
    }
    if (link_ != Link::DOWN) check_answers();
    late_stops();
}

Health Terminator::health(uint64_t now) const {
    const uint64_t n = std::max(now, now_);
    Health h;
    h.link = link_; h.drive = drive_; h.hb_age_ms = vs_.hb_count && n >= vs_.hb_ms ? n - vs_.hb_ms : 0;
    h.rx = parser_.stats(); h.tx_frames = tx_frames_; h.setpoints = setpoints_;
    h.clamped = clamped_; h.ack_timeouts = ack_timeouts_; h.last_reason = last_reason_;
    h.cmds_refused = cmds_refused_; h.last_cmd_refuse = last_cmd_refuse_; h.config_error = config_error_;
    h.withdrawn = withdrawn_;
    for (size_t i = 0; i < kStops; ++i) {
        if (!stops_[i].want) continue;
        h.stops |= 1u << i; h.stop_tries = std::max(h.stop_tries, stops_[i].tries);
        h.stop_age_ms = std::max(h.stop_age_ms, n - std::min(n, stops_[i].since));
    }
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
