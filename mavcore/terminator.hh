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
// consistent; a callback may call back into the class.
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "mavcore/outbox.hh"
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
                              UNKNOWN_REQUEST, STALE_DATA };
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
    ACK_TIMEOUT,        // code = command. value = 0: unanswered; else the request was withdrawn unsent, Refuse says why
    STATUSTEXT,         // value = severity
    CLAMPED,
    DATA_STALE,         // a stream the rules need (RC, EKF) stopped while driving: HOLD
    ENGAGE_FAILED,      // GUIDED refused, unanswered, or not shown in time
};
const char* to_string(Ev);
struct Event { Ev kind; uint32_t code = 0; int32_t value = 0; std::string text; };

// which feed a command came from: each has its own sequence numbers
enum class CmdSource : uint8_t { DRIVE = 0, ACKERMANN = 1 };

struct Config {
    uint8_t  sysid = 1;              // our identity: the vehicle's system, an onboard computer
    uint8_t  compid = 191;
    uint8_t  vehicle_sysid = 1;      // the autopilot we terminate: the only heartbeat taken (compid 1, a rover)
    uint32_t hb_period_ms = 1000;
    uint32_t stale_ms = 1500;        // no frame at all from the autopilot: STALE
    uint32_t hb_stale_ms = 3500;     // frames but no heartbeat (mode / armed unknown): STALE
    uint32_t down_ms = 5000;         // : DOWN
    uint32_t setpoint_period_ms = 50;
    uint32_t setpoint_ttl_ms = 100;  // a setpoint that has not left by then is dropped (and never outlives its command)
    uint32_t cmd_fresh_ms = 300;     // rule 1: a gap in the commands, or between two ticks, of this or more ends the drive
    uint32_t first_cmd_ms = 1000;    // rule 1: engaged, but no command at all for this long: the same
    uint32_t engage_timeout_ms = 3000;
    uint32_t ack_timeout_ms = 500;
    uint8_t  ack_tries = 3;          // HOLD, disarm and stream requests; arm / GUIDED / MANUAL are sent ONCE
    uint32_t data_stale_ms = 1500;   // RC and EKF reports older than this are unknown, not "fine"
    float    v_max = 1.0f;           // m/s      (rule 7)
    float    omega_max = 1.0f;       // rad/s
    float    accel_max = 1.0f;       // m/s^2, slew towards a higher |v|
    float    decel_max = 2.5f;       // m/s^2, slew towards zero
    float    alpha_max = 3.0f;       // rad/s^2
    bool     arm_needs_position = false;   // arming: the attitude is enough; engaging always needs a position
    uint8_t  rc_steer_ch = 1, rc_thr_ch = 3;   // RCMAP defaults
    uint16_t rc_deadband = 60;       // us around 1500
    // requested stream rates, Hz (0 = not requested). ArduRover's loop is 50 Hz: it refuses 50 Hz streams.
    float hz_attitude = 25, hz_local_pos = 25, hz_global_pos = 10, hz_gps = 5, hz_ekf = 5,
          hz_sys = 2, hz_battery = 1, hz_rc = 10, hz_servo = 10;
};

struct VehicleState {
    // HEARTBEAT
    uint8_t  vsysid = 0, vcompid = 0;
    uint32_t mode = INITIALISING;
    bool     armed = false;
    uint8_t  system_status = 0;
    uint64_t hb_ms = 0;              // our time of the last autopilot heartbeat
    uint64_t rx_ms = 0;              // our time of the last frame from the autopilot
    uint64_t hb_count = 0;
    // ATTITUDE (rad, rad/s; NED, FRD)
    bool  have_att = false; uint32_t att_boot_ms = 0; uint64_t att_ms = 0;
    float roll = 0, pitch = 0, yaw = 0, rollspeed = 0, pitchspeed = 0, yawspeed = 0;
    // LOCAL_POSITION_NED (m, m/s; the EKF origin)
    bool  have_pos = false; uint32_t pos_boot_ms = 0; uint64_t pos_ms = 0;
    float n = 0, e = 0, d = 0, vn = 0, ve = 0, vd = 0;
    // GLOBAL_POSITION_INT / GPS_RAW_INT
    int32_t lat = 0, lon = 0, alt_mm = 0;
    uint8_t gps_fix = 0, gps_sats = 0; uint16_t gps_eph = 0xFFFF;
    // EKF_STATUS_REPORT
    bool have_ekf = false; uint64_t ekf_ms = 0; uint16_t ekf_flags = 0;
    float ekf_vel_var = 0, ekf_pos_var = 0, ekf_compass_var = 0;
    // SYS_STATUS / BATTERY_STATUS
    uint32_t sensors_present = 0, sensors_enabled = 0, sensors_health = 0;
    float battery_v = 0, battery_a = 0; int8_t battery_pct = -1;
    // RC_CHANNELS / SERVO_OUTPUT_RAW
    bool have_rc = false; uint64_t rc_ms = 0;
    uint8_t rc_count = 0; uint16_t rc[8] = {}; uint8_t rc_rssi = 0;
    uint16_t servo[4] = {};
};

// The contract's ego frame: ENU at the drive-axle centre.
struct Ego {
    bool   valid = false;        // position and attitude fresh and the EKF reports a position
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
    uint64_t tx_frames = 0, setpoints = 0, clamped = 0, ack_timeouts = 0;
    Ev last_reason = Ev::LINK_DOWN;   // the last transition that stopped or refused driving
};

class Terminator {
public:
    using SendFn  = std::function<void(const uint8_t*, size_t)>;
    using EventFn = std::function<void(const Event&)>;
    Terminator(Config cfg, Outbox& out, EventFn ev);
    Terminator(Config cfg, SendFn send, EventFn ev);     // a channel that takes every frame at once

    // now_ms: when the bytes were READ; it may lie before the latest tick, the samples then have that age
    void on_bytes(const uint8_t* data, size_t n, uint64_t now_ms);
    // The byte channel was closed or replaced: the link is DOWN, and nothing of the old connection counts any
    // more (parser, samples, requests, the drive). ESTOP and YIELDED stay; so does the duty to leave GUIDED.
    void disconnected(uint64_t now_ms);
    void tick(uint64_t now_ms);                     // every 10..20 ms

    // the command: v m/s forward, omega rad/s + left (ENU). seq is monotone per source: a repeated or
    // slightly older one is dropped (a restarted publisher, far behind, is accepted).
    void set_cmd(float v, float omega, uint32_t seq, uint64_t now_ms, CmdSource src = CmdSource::DRIVE);
    // Ackermann form: omega = v tan(steer) / wheelbase; a wheelbase <= 0 is not a command
    void set_cmd_ackermann(float v, float steer, float wheelbase, uint32_t seq, uint64_t now_ms);

    Refuse arm(uint64_t now_ms);        // rule 5; sent once, never forced
    Refuse disarm(uint64_t now_ms);     // ends driving (zero, HOLD); sent whenever the link is not DOWN
    Refuse engage(uint64_t now_ms);     // IDLE, HOLD, armed, position, sticks: request GUIDED
    void   disengage(uint64_t now_ms);  // zero; HOLD if the mode is ours; IDLE. YIELDED stays
    void   estop(uint64_t now_ms);      // zero, HOLD, forced disarm, repeated until the heartbeat shows both; latched
    Refuse release(uint64_t now_ms);    // YIELDED -> IDLE; ESTOP -> IDLE only once the e-stop is confirmed
    Refuse set_mode(uint32_t mode, uint64_t now_ms);   // HOLD, GUIDED, MANUAL only

    const VehicleState& state() const { return vs_; }
    Health health(uint64_t now_ms) const;
    Ego ego(uint64_t now_ms) const;
    Link link() const { return link_; }
    Drive drive() const { return drive_; }
    bool ekf_position_ok() const;       // false when the EKF report is stale
    bool sticks_neutral() const;        // false when the RC report is stale (and RC was requested)
    bool rc_fresh() const;
    bool estop_confirmed() const { return estop_confirmed_; }
    size_t pending_commands() const { return slots_.size(); }

private:
    // One slot per command key: a new request REPLACES a pending one of the same key (arm / disarm share
    // 400, all modes share 176), so a superseded request is never sent again and an ACK is never taken
    // for the wrong request.
    struct Slot {
        uint16_t command; uint32_t key2;      // key2: the message id for SET_MESSAGE_INTERVAL, else 0
        float p1, p2; uint8_t max_tries, tries; bool sent; uint64_t sent_ms;
        uint64_t asked_ms;                                              // when it was requested
        uint64_t key() const { return (uint64_t(command) << 32) | key2; }
        bool stop() const { return (command == 400 && p1 < 0.5f) || (command == 176 && p2 == float(HOLD)); }
    };
    struct Stream { uint32_t id; float hz; uint64_t rx_ms; uint64_t req_ms; bool seen; bool requested; uint8_t asks; };

    void enter(uint64_t now);
    void leave();
    uint64_t age(uint64_t t) const { return now_ >= t ? now_ - t : 0; }
    void step();
    void check_deadlines();            // what has expired by now_: link, engagement, commands, our own ticks, reports
    void check_requests();             // unsent arm / mode requests whose conditions no longer hold
    void handle(const mav::Frame& f);
    template <class M> bool tx(const M& m, Out kind, uint64_t key, uint64_t expires);
    bool tx_command(uint16_t cmd, float p1, float p2, uint8_t confirmation, uint64_t key, bool stop, uint64_t expires);
    void request(uint16_t cmd, float p1, float p2, uint8_t tries, uint32_t key2 = 0);
    void purge_drive_requests();       // pending arm and GUIDED / MANUAL: gone
    void pump_commands();
    void request_streams(bool all);
    void send_setpoint(float v, float omega);
    void set_link(Link l);
    void forget_vehicle();             // samples and identity; mode and armed stay as last seen, for display
    void clear_slots();
    Refuse arm_blocked() const;        // the conditions, whatever the drive state
    Refuse engage_blocked() const;
    bool guided_unsettled() const;     // GUIDED has gone out and we do not know yet what became of it
    void end_drive(Drive to, bool hold);                        // the only way out of ENGAGING / ACTIVE
    void stop_driving(Drive to, Ev why, bool hold, int32_t value = 0, std::string text = {});   // the same, with its event
    void emit(Ev k, uint32_t code = 0, int32_t value = 0, std::string text = {});
    Stream* stream(uint32_t id);

    Config cfg_; std::unique_ptr<Outbox> own_out_; Outbox* out_; EventFn ev_;
    mav::Parser parser_;
    VehicleState vs_;
    uint64_t now_ = 0;
    uint64_t rx_now_ = 0;                  // when the bytes being parsed were read (<= now_)
    uint64_t last_tick_ms_ = 0; bool ticked_ = false;
    bool kick_ = false;                    // something must go out now, not at the next tick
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
    std::vector<Slot> slots_;
    std::vector<Stream> streams_;
    // the command
    bool have_cmd_ = false; uint64_t cmd_ms_ = 0;
    bool have_seq_[2] = {false, false}; uint32_t cmd_seq_[2] = {0, 0};
    float cmd_v_ = 0, cmd_w_ = 0;      // clamped target
    float out_v_ = 0, out_w_ = 0;      // slewed output
    // the drive state's timers
    uint64_t engage_ms_ = 0, active_ms_ = 0, zero_until_ms_ = 0, estop_tx_ms_ = 0, stale_hold_ms_ = 0;
    bool guided_seen_ = false;         // a heartbeat showed GUIDED since the engage
    uint64_t undo_guided_until_ms_ = 0;    // an engage ended with GUIDED unanswered: if it still comes, HOLD
    uint64_t disarm_ms_ = 0; bool disarm_asked_ = false;       // armed is believed only from a later heartbeat
    uint64_t other_mode_ms_ = 0; bool other_mode_asked_ = false;   // HOLD likewise, after our own MANUAL / GUIDED
    bool guided_acked_ = false, estop_tx_done_ = false, estop_confirmed_ = false;
    bool zero_while_stale_ = false;    // the link went stale while we drove: zeros until DOWN, HOLD on return
    bool hold_on_return_ = false;
};

}  // namespace mavcore
