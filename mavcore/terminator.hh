// terminator.hh: the MAVLink connector's logic (no Theia, no I/O, time injected): the link state
// machine, the stream requests, the vehicle state, the command path to ArduRover GUIDED, arm / mode
// requests with their acknowledgements, and the failsafe rules (README.md, "Rules").
// The Theia node MavCtrl and the SITL test drive the same class.
//
// Time: every entry takes `now_ms` (any monotonic clock). The class keeps its own non-decreasing copy,
// so stamps taken on two threads or two clock reads a few ms apart never produce a negative age.
// Deadlines come before data: each entry first settles what has expired by its `now_ms`, then takes what it
// brings. So a late command or report never hides the gap before it, and a tick that comes late is a gap too.
// Callbacks: events are delivered at the END of the entry that caused them, when the state is
// consistent; a callback may call back into the class. It then only changes the state.
// Sending: no entry sends by itself. At the end of the outermost entry, after the callbacks, dispatch() is the one
// writer: before every frame, and before the rest of one that is half out, it reads the clock anew, settles the
// deadlines and the conditions, and only then builds the next frame. A tick sends everything that is due, any other
// entry only a stop.
// Stops: forced disarm, HOLD and disarm are not requests that somebody answers but a state: required, until a
// heartbeat of the current connection, read after the stop had left, shows the effect. Till then they are sent again,
// and nothing that would move the vehicle is accepted.
#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "mavcore/channel.hh"
#include "mavcore/clock_map.hh"
#include "mavcore/stick.hh"
#include "mavproto/mav_frame.hh"

namespace mavcore {

// ArduRover custom modes (Rover/mode.h, Mode::Number)
enum RoverMode : uint32_t { MANUAL = 0, ACRO = 1, STEERING = 3, HOLD = 4, LOITER = 5, AUTO = 10,
                            RTL = 11, SMART_RTL = 12, GUIDED = 15, INITIALISING = 16 };
const char* mode_name(uint32_t m);

enum class Link  : uint8_t { DOWN, SYNC, UP, STALE };
// IDLE: no setpoints. ENGAGING: GUIDED requested. ACTIVE: commands flow. ZEROING: no longer entered (a stale
// command ends the drive); the number is the contract's. YIELDED: a person or a failsafe took over (mode, arming
// or sticks changed without our request); only release() ends it. ESTOP: zero + HOLD + disarm until release().
enum class Drive : uint8_t { IDLE, ENGAGING, ACTIVE, ZEROING, YIELDED, ESTOP };
const char* to_string(Link);
const char* to_string(Drive);

enum class Refuse : uint8_t { OK, LINK, MODE, NOT_ARMED, EKF, FAILSAFE, CMD_NOT_ZERO, STICKS, ESTOP, BUSY,
                              UNKNOWN_REQUEST, STALE_DATA, CONFIG, STOPPING, TOO_SOON };
const char* to_string(Refuse);

enum class Ev : uint8_t {
    LINK_SYNC, LINK_UP, LINK_STALE, LINK_DOWN,
    MODE, ARMED, DISARMED,
    ENGAGED,            // GUIDED acknowledged and shown by the heartbeat: commands flow
    CMD_STALE,          // no longer emitted (the number is the contract's)
    CMD_HOLD,           // rule 1: no command in time, or we stood still: HOLD requested, a new engage is needed. value = the gap, ms
    YIELD_MODE,         // rule 4: mode changed by someone else
    YIELD_DISARMED,     // rule 4: disarmed while driving
    YIELD_STICKS,       // rule 6: operator sticks moved in GUIDED
    ESTOP, RELEASED,
    ACK,                // code = command, value = MAV_RESULT
    ACK_TIMEOUT,        // code = command: sent, unanswered or without effect
    STATUSTEXT,         // value = severity
    CLAMPED,            // rule 7: commands began to exceed a limit
    DATA_STALE,         // a report the rules need (RC, EKF) stopped, or lost its channel, while driving: HOLD
    ENGAGE_FAILED,      // GUIDED refused, unanswered, or not shown in time
    REPLY,              // the node's
    WITHDRAWN,          // an accepted request never left. code = command, value = Refuse (why)
    CONDITION_LOST,     // the EKF lost its position, or a failsafe came, while driving: HOLD. value = Refuse
    CMD_REFUSED,        // code = CmdRefuse, value = how many since the last event of this kind
    RELEASE_NEEDED,     // the controller has set its parking brake: only a person releases it, and only then an engage works
};
const char* to_string(Ev);
struct Event { Ev kind; uint32_t code = 0; int32_t value = 0; std::string text; };

// Why a command was not taken (the numbers are the contract's MavCmdRefuse).
enum class CmdRefuse : uint8_t { OK, UNDATED, EXPIRED, FUTURE, ORDER, INVALID, UNSUPPORTED, OTHER_FEED, DISABLED };
const char* to_string(CmdRefuse);

// The two command feeds. ts_ms is when the publisher made the command, on the clock of `now_ms`.
struct TwistCmd { float v = 0, omega = 0; uint64_t ts_ms = 0; uint32_t seq = 0; };        // m/s forward, rad/s + left (ENU)
struct SteerCmd { float v = 0, steer = 0; uint32_t path = 0; uint64_t ts_ms = 0; uint32_t seq = 0; };   // rad, + left; path 0 only

struct Config {
    uint8_t  sysid = 1;              // our identity: the vehicle's system, an onboard computer
    uint8_t  compid = 191;
    uint8_t  vehicle_sysid = 1;      // the autopilot we terminate: the only heartbeat taken (compid 1, a rover)
    uint32_t hb_period_ms = 1000;
    uint32_t stale_ms = 1500;        // no frame at all from the autopilot: STALE
    uint32_t hb_stale_ms = 3500;     // frames but no heartbeat (mode / armed unknown): STALE
    uint32_t down_ms = 5000;         // : DOWN
    uint32_t setpoint_period_ms = 50;
    uint32_t setpoint_ttl_ms = 100;  // half a setpoint, and the rest has not left by then: it is made invalid
    uint32_t cmd_fresh_ms = 300;     // rule 1: a newest command, or a gap between two ticks, of this age ends the drive
    uint32_t first_cmd_ms = 1000;    // rule 1: engaged, but no command at all for this long: the same
    uint32_t engage_timeout_ms = 3000;
    uint32_t ack_timeout_ms = 500;
    uint8_t  ack_tries = 3;          // stream requests; arm / GUIDED / MANUAL are sent ONCE
    uint32_t stop_slow_ms = 1000;    // a stop without effect: ack_tries times every ack_timeout_ms, then this often
    uint32_t partial_ms = 400;          // the rest of a frame comes within this time (280 bytes at 9600 baud: 292), or it was none
    uint32_t stop_unheard_ms = 10000;   // without a heartbeat, a stop that stands is sent for this long, then not until one comes
    uint32_t echo_ms = 1000;            // an ATTITUDE read this long ago dates no setpoint, and without one nothing moves
    uint32_t refused_quiet_ms = 2100;    // after a refused mode request: the controller wants 2 s without one
    uint32_t data_stale_ms = 1500;   // RC and EKF reports older than this are unknown, not "fine"
    float    v_max = 1.5f;           // m/s      (rule 7)
    float    omega_max = 1.0f;       // rad/s
    float    accel_max = 1.0f;       // m/s^2, slew towards a higher |v|
    float    decel_max = 2.5f;       // m/s^2, slew towards zero
    float    alpha_max = 3.0f;       // rad/s^2
    float    wheelbase = 0.6f;       // m: omega = v tan(steer) / wheelbase
    float    steer_max = 1.2f;       // rad: a larger steering angle is not a command
    bool     accept_ackermann = true;
    bool     arm_needs_position = false;   // arming: the attitude is enough; engaging always needs a position
    uint8_t  rc_steer_ch = 1, rc_thr_ch = 3;   // RCMAP defaults
    uint16_t rc_deadband = 60;       // us around 1500
    // requested stream rates, Hz (0 = not requested). ArduRover's loop is 50 Hz: it refuses 50 Hz streams.
    float hz_attitude = 25, hz_local_pos = 25, hz_global_pos = 10, hz_gps = 5, hz_ekf = 5,
          hz_sys = 2, hz_battery = 1, hz_rc = 10, hz_servo = 10;
    bool timesync = false;           // ask the controller for its clock (clock_map.hh): five times quickly, then once a second
    std::string error;               // set by whoever read the values and could not (params.hh)
};
// Empty, or the first value that cannot be used. A terminator with such a config runs on the defaults, shows
// the vehicle and stops it, but refuses to arm, to engage and every mode except HOLD.
std::string config_error(const Config&);

constexpr float kUnknown = std::numeric_limits<float>::quiet_NaN();

// The controller's parking brake, as its status texts tell. A text can get lost, so this is for people to read: no
// rule here depends on it.
enum class Brake : uint8_t { UNKNOWN, SET, RELEASED };

// What the autopilot reported last. have_*: a report came on this connection; *_ms: our time of it.
struct VehicleState {
    // HEARTBEAT. mode and armed stay as last seen when the link is DOWN (have_hb = false)
    uint8_t  vsysid = 0, vcompid = 0;
    bool     have_hb = false;
    uint32_t mode = INITIALISING;
    bool     armed = false;
    uint8_t  system_status = 0;
    uint64_t hb_ms = 0;              // our time of the last autopilot heartbeat
    uint64_t rx_ms = 0;              // our time of the last frame from the autopilot
    uint64_t hb_count = 0;
    // ATTITUDE (rad, rad/s; NED, FRD)
    bool  have_att = false; uint32_t att_boot_ms = 0; uint64_t att_ms = 0;
    float roll = kUnknown, pitch = kUnknown, yaw = kUnknown, rollspeed = kUnknown, pitchspeed = kUnknown, yawspeed = kUnknown;
    // LOCAL_POSITION_NED (m, m/s; the EKF origin)
    bool  have_pos = false; uint32_t pos_boot_ms = 0; uint64_t pos_ms = 0;
    float n = kUnknown, e = kUnknown, d = kUnknown, vn = kUnknown, ve = kUnknown, vd = kUnknown;
    // GLOBAL_POSITION_INT / GPS_RAW_INT
    bool have_gpos = false; uint64_t gpos_ms = 0;
    double lat = kUnknown, lon = kUnknown; float alt = kUnknown;      // deg, m AMSL
    bool have_gps = false; uint64_t gps_ms = 0;
    uint8_t gps_fix = 0, gps_sats = 0; uint16_t gps_eph = 0xFFFF;
    // EKF_STATUS_REPORT
    bool have_ekf = false; uint64_t ekf_ms = 0; uint16_t ekf_flags = 0;
    float ekf_vel_var = kUnknown, ekf_pos_var = kUnknown, ekf_compass_var = kUnknown;
    // SYS_STATUS / BATTERY_STATUS. NaN, -1: the autopilot does not know
    bool have_sys = false; uint64_t sys_ms = 0;
    uint32_t sensors_present = 0, sensors_enabled = 0, sensors_health = 0;
    float battery_v = kUnknown, battery_a = kUnknown; int8_t battery_pct = -1;
    // RC_CHANNELS / SERVO_OUTPUT_RAW
    bool have_rc = false; uint64_t rc_ms = 0;
    uint8_t rc_count = 0; uint16_t rc[8] = {}; uint8_t rc_rssi = 0;
    bool have_servo = false; uint64_t servo_ms = 0;
    uint16_t servo[4] = {};
    Brake brake = Brake::UNKNOWN;
};

// The contract's ego frame: ENU at the drive-axle centre. z is what the autopilot reports: its height above the EKF's origin,
// neither above the ground (the contract's base_link) nor of the axle (the geometry master's). Nothing here converts it.
struct Ego {
    bool   valid = false;        // position and attitude fresh and of the same moment, and the EKF reports a position
    double x = 0, y = 0, z = 0;  // m: east, north, up
    double heading = 0;          // rad, CCW from +x (east)
    float  speed = 0;            // m/s along heading, signed
    float  yaw_rate = 0;         // rad/s, + left
    uint32_t boot_ms = 0;        // the autopilot's time of the position sample
};

struct Health {
    Link link = Link::DOWN; Drive drive = Drive::IDLE;
    uint64_t hb_age_ms = 0;
    mav::ParserStats rx;
    uint64_t tx_frames = 0, setpoints = 0, clamped = 0, ack_timeouts = 0, cmds_refused = 0;
    CmdRefuse last_cmd_refuse = CmdRefuse::OK;
    Ev last_reason = Ev::LINK_DOWN;   // the last transition that stopped or refused driving
    std::string config_error;
    uint64_t withdrawn = 0;           // frames made invalid, and requests taken back before they had left
    uint32_t stops = 0;               // required and not shown yet: 1 forced disarm, 2 HOLD, 4 disarm
    uint32_t stop_tries = 0;          // how often sent (the most of them), on this connection
    uint64_t stop_age_ms = 0;         // since the oldest was asked for
};

class Terminator {
public:
    using SendFn  = std::function<void(const uint8_t*, size_t)>;
    using EventFn = std::function<void(const Event&)>;
    Terminator(Config cfg, Channel& ch, EventFn ev);
    Terminator(Config cfg, SendFn send, EventFn ev);     // a channel that takes every frame at once; time is the callers'

    // now_ms: when the bytes were READ; it may lie before the latest tick, the samples then have that age
    void on_bytes(const uint8_t* data, size_t n, uint64_t now_ms);
    // The byte channel was closed or replaced: the link is DOWN, and nothing of the old connection counts any
    // more (parser, samples, requests, the drive). ESTOP and YIELDED stay; so does the duty to leave GUIDED.
    void disconnected(uint64_t now_ms);
    void tick(uint64_t now_ms);                     // every 10..20 ms
    void poll(uint64_t now_ms);                     // only what cannot wait for a tick: a stop, and its rest

    // The commands. Order within a feed is by ts_ms, then seq. Not taken: undated, from the future, cmd_fresh_ms
    // old, not newer than the feed's last, not finite, steered beyond steer_max, a path other than 0. The feed whose
    // command comes first after an engage drives until the drive ends; the other is refused. A current command of the
    // driving feed that cannot be followed ends the drive. A command made before the engage took effect moves nothing.
    CmdRefuse set_cmd(const TwistCmd& c, uint64_t now_ms);
    CmdRefuse set_cmd(const SteerCmd& c, uint64_t now_ms);

    Refuse arm(uint64_t now_ms);        // rule 5; sent once, never forced
    Refuse disarm(uint64_t now_ms);     // ends driving (zero, HOLD); sent whenever the link is not DOWN
    Refuse engage(uint64_t now_ms);     // IDLE, HOLD, armed, position, sticks: request GUIDED
    void   disengage(uint64_t now_ms);  // zero; HOLD if the mode is ours; IDLE. YIELDED stays
    // Forced disarm, HOLD, zero, repeated until one heartbeat shows both; latched. While it is not confirmed another
    // call changes nothing; after that it is a new stop.
    void   estop(uint64_t now_ms);
    Refuse release(uint64_t now_ms);    // YIELDED -> IDLE; ESTOP -> IDLE only once the e-stop is confirmed
    Refuse set_mode(uint32_t mode, uint64_t now_ms);   // HOLD, GUIDED, MANUAL only

    const VehicleState& state() const { return vs_; }
    Health health(uint64_t now_ms) const;
    Ego ego(uint64_t now_ms) const;
    const ClockMap& clock() const { return clock_; }     // the controller's clock on ours
    const StickReport& stick() const { return stick_; }  // the rider's stick, as the controller sees it
    const StandsReport& stands() const { return stands_; }
    Link link() const { return link_; }
    Drive drive() const { return drive_; }
    bool ekf_position_ok() const;       // false when the EKF report is stale
    bool sticks_neutral() const { return rc_state() == Refuse::OK; }
    bool rc_fresh() const;
    bool estop_confirmed() const { return estop_confirmed_; }
    size_t pending_commands() const { size_t n = slots_.size(); for (const Stop& x : stops_) n += x.want; return n; }
    bool stop_waits() const;            // a stop is required that has not left yet

private:
    // One slot per command key for what is asked once (arm, GUIDED, MANUAL) and for the streams: a new request
    // REPLACES a pending one of the same key, so an ACK is never taken for the wrong one.
    struct Slot {
        uint16_t command; uint32_t key2;      // key2: the message id for SET_MESSAGE_INTERVAL, else 0
        float p1, p2; uint8_t max_tries; uint64_t id; uint64_t asked_ms;
        uint8_t tries = 0; bool sent = false; uint64_t sent_ms = 0;     // sent: completely
        uint64_t left_ms = 0;                                           // when it left; sent_ms may be put off
        uint64_t not_before = 0;                                        // the channel refused it: when to try again
    };
    // The stops, in the order in which they leave when more than one has not left yet.
    enum : size_t { kForce, kHold, kDisarm, kStops };
    struct Stop {
        bool want = false, strict = false;    // strict: HOLD itself; else any mode that somebody else has chosen since
        bool driving = false;                 // HOLD that ends our own drive: the mode it is to end is GUIDED
        uint32_t from = 0;                    // HOLD and disarm: the mode when it was asked for
        uint64_t since = 0, due = 0;
        uint64_t heard_from = 0;                                        // what was read before this is from before it was asked for
        // on this connection, and forgotten with it: it has left completely, `tries` times, first at first_ms, last at sent_ms
        uint32_t tries = 0; uint64_t first_ms = 0, sent_ms = 0;
        bool acked = false, shown = false, said = false;                // shown: but not yet together with the others
        bool moved = false, told = false;     // asked for on an earlier connection; it is known that it is held back
        bool taken = false;                                             // HOLD: a person drives instead; no new connection asks again
    };
    // What dispatch() writes, or has begun to write.
    struct Frame {
        enum What : uint8_t { NONE, STOP, ZERO, HEARTBEAT, REQUEST, SETPOINT, CLOCK } what = NONE;
        size_t stop = 0; uint64_t id = 0, expires = 0; float v = 0, w = 0; bool spoilt = false;
        uint8_t buf[mav::kMaxFrame]; size_t n = 0;
    };
    struct Stream { uint32_t id; float hz; uint64_t rx_ms; uint64_t req_ms; bool seen; bool requested; uint8_t asks; };

    void enter(uint64_t now);
    void parse(const uint8_t* data, size_t n);      // n = 0: gives the first byte that waits up
    void check_partial();
    void leave();
    uint64_t age(uint64_t t) const { return now_ >= t ? now_ - t : 0; }
    void step();
    void check_deadlines();            // what has expired by now_: link, engagement, commands, our own ticks, reports
    void check_requests();             // unsent arm / mode requests whose conditions no longer hold
    // the one writer
    void dispatch(bool all);
    bool next(bool all);               // what leaves now, into out_; false: nothing
    bool ask_clock();                  // the last in the row: everything else goes before it
    void look();                       // the clock, and what has expired or changed by it
    enum class Go : uint8_t { YES, WAIT, NO };       // WAIT: what has been received comes first. NO: it is not right any more
    Go judge();                        // out_, immediately before every write(), its first one or a later one
    bool wanted() const;               // out_: still right?
    void begun(); void finished(); void refused();
    uint32_t date(uint64_t made_ms) const;
    bool datable() const { return !echoes_.empty() && age(echoes_.back().read_ms) < cfg_.echo_ms; }
    void echo(uint32_t stamp);         // an ATTITUDE: the controller's clock
    template <class M> void build(Frame::What what, const M& m);
    void build_command(Frame::What what, uint16_t cmd, float p1, float p2, uint8_t confirmation);
    void build_setpoint(Frame::What what, float v, float omega, uint64_t made_ms);
    // stops
    void require(size_t stop);
    bool stopping() const;
    bool may_send(size_t i) const;     // a stop that stands, its effect not shown, and not into silence for ever
    bool may_force() const;            // the forced disarm: a person may have taken the chair meanwhile
    bool stop_due() const;
    bool zero_due() const;
    bool zero_wanted() const;
    void stop_evidence();              // on a heartbeat
    void release_needed();
    void set_brake(bool set);
    void late_stops();                 // unanswered ones become an event, once
    // requests
    void withdraw(const Slot& s, Refuse why, const char* text);   // its event, if it never left; the caller erases it
    bool effect_seen(const Slot& s) const;                        // a heartbeat since it left shows what it asked for
    void handle(const mav::Frame& f);
    void request(uint16_t cmd, float p1, float p2, uint8_t tries, uint32_t key2 = 0);
    void require_hold(bool strict = false);
    void purge_drive_requests(Refuse why = Refuse::BUSY, const char* text = "superseded");       // pending arm and GUIDED / MANUAL: gone
    void check_answers();              // sent requests: done, unanswered, or to be sent again
    void request_streams(bool all);
    void set_link(Link l);
    void lost();                       // the autopilot we knew is gone: DOWN now
    void forget_vehicle();             // samples and identity; mode and armed stay as last seen
    bool newer(bool have, uint32_t last_boot, uint32_t boot);     // false: drop the sample (a restart: lost(), too)
    void clear_slots();
    Refuse rc_state() const;           // STALE_DATA: unknown, STICKS: moved
    Refuse ekf_state() const;          // STALE_DATA: unknown, EKF: no position
    Refuse arm_blocked() const;        // the conditions, whatever the drive state
    Refuse engage_blocked() const;
    bool guided_unsettled() const;     // GUIDED has gone out and we do not know yet what became of it
    void end_drive(Drive to, bool hold);                        // the only way out of ENGAGING / ACTIVE
    void stop_driving(Drive to, Ev why, bool hold, int32_t value = 0, std::string text = {});   // the same, with its event
    CmdRefuse take(int feed, float v, float omega, uint64_t ts, uint32_t seq, CmdRefuse form, const std::string& what);
    void refuse_cmd(CmdRefuse r, const std::string& what, bool now);
    void emit(Ev k, uint32_t code = 0, int32_t value = 0, std::string text = {});
    Stream* stream(uint32_t id);

    std::string config_error_; Config cfg_; std::unique_ptr<Channel> own_ch_; Channel* ch_; EventFn ev_;
    mav::Parser parser_;
    struct Mark { uint64_t end, ms; };
    std::vector<Mark> marks_;                     // when the bytes up to `end` were read, for what the parser still holds
    VehicleState vs_;
    struct Echo { uint32_t ahead; uint64_t read_ms; };       // ahead: the controller's stamp minus our time of the reading
    ClockMap clock_;
    StickReport stick_;
    StandsReport stands_;
    std::deque<Echo> echoes_; uint32_t echo_last_ = 0;       // `ahead` falls from the front to the back
    uint64_t conn_ms_ = 0; bool heard_ = false;              // this connection: since when, and a heartbeat has come on it
    uint64_t now_ = 0;
    uint64_t rx_now_ = 0;                  // when the bytes being parsed were read (<= now_)
    uint64_t last_tick_ms_ = 0; bool ticked_ = false;
    bool all_ = false;                     // a tick: everything that is due may leave
    bool in_bytes_ = false;                // on_bytes(): what is asked for now is older than the rest of these bytes
    int depth_ = 0;                        // entries on the stack (callbacks may call back in)
    std::vector<Event> evq_;
    std::vector<uint8_t> rx_defer_;        // bytes fed from inside a parser callback
    bool in_feed_ = false;
    Link link_ = Link::DOWN; Drive drive_ = Drive::IDLE;
    Ev last_reason_ = Ev::LINK_DOWN;
    uint8_t tx_seq_ = 0;
    uint64_t tx_frames_ = 0, setpoints_ = 0, clamped_ = 0, ack_timeouts_ = 0;
    bool hb_sent_ = false, sp_sent_ = false;
    uint64_t last_hb_tx_ = 0, last_sp_tx_ = 0, link_since_ = 0;
    std::vector<Slot> slots_; uint64_t slot_ids_ = 0;
    Stop stops_[kStops];
    Frame out_; bool out_begun_ = false; uint64_t drive_id_ = 0;              // drive_id_: which drive a setpoint belongs to
    uint64_t withdrawn_ = 0, hb_not_before_ = 0, quiet_until_ms_ = 0;
    bool arm_sent_ = false, mode_sent_ = false;      // on this connection: whose ACKs concern us
    std::vector<Stream> streams_;
    bool rc_seen_ = false;             // there was a receiver; it stays needed for as long as this object lives
    // the commands: each feed's last, and the one that drives
    struct Feed { bool have = false; uint64_t ts = 0; uint32_t seq = 0; bool moves = false, clamped = false; uint64_t said_ms = 0; };
    Feed feeds_[2];
    int owner_ = -1;                   // the feed that drives, -1: none yet
    struct Refused { uint64_t n = 0, said_ms = 0; bool said = false; };
    Refused refused_[9]; uint64_t cmds_refused_ = 0; CmdRefuse last_cmd_refuse_ = CmdRefuse::OK;
    bool have_cmd_ = false; uint64_t cmd_ms_ = 0;      // the driving command; cmd_ms_: when it was made
    float cmd_v_ = 0, cmd_w_ = 0;      // clamped target
    float out_v_ = 0, out_w_ = 0;      // slewed output
    // the drive state's timers
    uint64_t engage_ms_ = 0, active_ms_ = 0;
    bool guided_out_ = false; uint64_t guided_out_ms_ = 0;         // the engage's GUIDED has left
    bool guided_seen_ = false;         // a heartbeat showed GUIDED since it left
    uint64_t undo_guided_until_ms_ = 0;    // an engage ended with GUIDED unanswered: if it still comes, HOLD
    uint64_t other_mode_ms_ = 0; bool other_mode_asked_ = false;   // HOLD is believed only from a later heartbeat than our own MANUAL / GUIDED
    bool guided_acked_ = false, estop_confirmed_ = false;
};

}  // namespace mavcore
