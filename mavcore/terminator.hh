// terminator.hh: the MAVLink connector's logic (no Theia, no I/O, time injected): the link state
// machine, the stream requests, the vehicle state, the command path to ArduRover GUIDED, arm / mode
// requests with their acknowledgements, and the failsafe rules of docs/WC-DESIGN.md section 3.
// The Theia node MavCtrl and the SITL test drive the same class.
#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <string>

#include "mavproto/mav_frame.hh"

namespace mavcore {

// ArduRover custom modes (Rover/mode.h, Mode::Number)
enum RoverMode : uint32_t { MANUAL = 0, ACRO = 1, STEERING = 3, HOLD = 4, LOITER = 5, AUTO = 10,
                            RTL = 11, SMART_RTL = 12, GUIDED = 15, INITIALISING = 16 };
const char* mode_name(uint32_t m);

enum class Link  : uint8_t { DOWN, SYNC, UP, STALE };
// IDLE: no setpoints. ENGAGING: GUIDED requested. ACTIVE: commands flow. ZEROING: command stale, zero
// velocity streamed. YIELDED: the autopilot left GUIDED without our request (operator / failsafe).
// ESTOP: zero + HOLD + disarm until release().
enum class Drive : uint8_t { IDLE, ENGAGING, ACTIVE, ZEROING, YIELDED, ESTOP };
const char* to_string(Link);
const char* to_string(Drive);

enum class Refuse : uint8_t { OK, LINK, MODE, NOT_ARMED, EKF, FAILSAFE, CMD_NOT_ZERO, STICKS, ESTOP, BUSY };
const char* to_string(Refuse);

enum class Ev : uint8_t {
    LINK_SYNC, LINK_UP, LINK_STALE, LINK_DOWN,
    MODE, ARMED, DISARMED,
    ENGAGED,            // GUIDED confirmed: commands flow
    CMD_STALE,          // rule 1: zero velocity streamed
    CMD_HOLD,           // rule 1: HOLD requested, a new engage is needed
    YIELD_MODE,         // rule 4: mode changed by someone else
    YIELD_DISARMED,     // rule 4: disarmed while driving
    YIELD_STICKS,       // rule 6: operator sticks moved in GUIDED
    ESTOP, RELEASED,
    ACK,                // code = command, value = MAV_RESULT
    ACK_TIMEOUT,        // code = command
    STATUSTEXT,         // value = severity
    CLAMPED,
};
struct Event { Ev kind; uint32_t code = 0; int32_t value = 0; std::string text; };

struct Config {
    uint8_t  sysid = 1;              // our identity: the vehicle's system, an onboard computer
    uint8_t  compid = 191;
    uint32_t hb_period_ms = 1000;
    uint32_t stale_ms = 1500;        // no autopilot heartbeat: STALE
    uint32_t down_ms = 5000;         // : DOWN
    uint32_t setpoint_period_ms = 50;
    uint32_t cmd_fresh_ms = 300;     // rule 1
    uint32_t cmd_hold_ms = 1000;
    uint32_t ack_timeout_ms = 500;
    uint8_t  ack_tries = 3;
    float    v_max = 1.0f;           // m/s      (rule 7)
    float    omega_max = 1.0f;       // rad/s
    float    accel_max = 1.0f;       // m/s^2, slew towards a higher |v|
    float    decel_max = 2.5f;       // m/s^2, slew towards zero
    float    alpha_max = 3.0f;       // rad/s^2
    bool     arm_needs_position = false;   // arming: the attitude is enough; engaging always needs a position
    uint8_t  rc_steer_ch = 1, rc_thr_ch = 3;   // RCMAP defaults
    uint16_t rc_deadband = 60;       // us around 1500
    // requested stream rates, Hz (0 = not requested)
    float hz_attitude = 25, hz_local_pos = 25,   // ArduRover's loop is 50 Hz: it refuses 50 Hz streams
          hz_global_pos = 10, hz_gps = 5, hz_ekf = 5,
          hz_sys = 2, hz_battery = 1, hz_rc = 10, hz_servo = 10;
};

struct VehicleState {
    // HEARTBEAT
    uint8_t  vsysid = 0, vcompid = 0;
    uint32_t mode = INITIALISING;
    bool     armed = false;
    uint8_t  system_status = 0;
    uint64_t hb_ms = 0;              // local time of the last autopilot heartbeat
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
    bool have_ekf = false; uint16_t ekf_flags = 0;
    float ekf_vel_var = 0, ekf_pos_var = 0, ekf_compass_var = 0;
    // SYS_STATUS / BATTERY_STATUS
    uint32_t sensors_present = 0, sensors_enabled = 0, sensors_health = 0;
    float battery_v = 0, battery_a = 0; int8_t battery_pct = -1;
    // RC_CHANNELS / SERVO_OUTPUT_RAW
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
    Terminator(Config cfg, SendFn send, EventFn ev);

    void on_bytes(const uint8_t* data, size_t n, uint64_t now_ms);
    void tick(uint64_t now_ms);                     // every 10..20 ms

    // the command: v m/s forward, omega rad/s + left (ENU); seq monotone, older ones are dropped
    void set_cmd(float v, float omega, uint32_t seq, uint64_t now_ms);
    // Ackermann form: omega = v tan(steer) / wheelbase
    void set_cmd_ackermann(float v, float steer, float wheelbase, uint32_t seq, uint64_t now_ms);

    Refuse arm(uint64_t now_ms);        // rule 5
    void   disarm(uint64_t now_ms);     // always sent
    Refuse engage(uint64_t now_ms);     // armed + position: request GUIDED, then commands flow
    void   disengage(uint64_t now_ms);  // zero, HOLD, IDLE
    void   estop(uint64_t now_ms);      // zero, HOLD, forced disarm; latched
    void   release(uint64_t now_ms);    // ESTOP / YIELDED -> IDLE
    Refuse set_mode(uint32_t mode, uint64_t now_ms);   // HOLD, GUIDED, MANUAL only

    const VehicleState& state() const { return vs_; }
    Health health(uint64_t now_ms) const;
    Ego ego(uint64_t now_ms) const;
    Link link() const { return link_; }
    Drive drive() const { return drive_; }
    bool ekf_position_ok() const;
    bool sticks_neutral() const;

private:
    struct Pending { uint16_t command; float p[7]; uint8_t tries; uint64_t sent_ms; bool sent; };
    void handle(const mav::Frame& f, uint64_t now);
    template <class M> void tx(const M& m);
    void command(uint16_t cmd, float p1 = 0, float p2 = 0, float p3 = 0, float p4 = 0, bool front = false);
    void pump_commands(uint64_t now);
    void request_streams();
    void send_setpoint(float v, float omega);
    void set_link(Link l, uint64_t now);
    void stop_driving(Drive to, Ev why, uint64_t now, bool hold);
    void emit(Ev k, uint32_t code = 0, int32_t value = 0, std::string text = {});

    Config cfg_; SendFn send_; EventFn ev_;
    mav::Parser parser_;
    VehicleState vs_;
    Link link_ = Link::DOWN; Drive drive_ = Drive::IDLE;
    Ev last_reason_ = Ev::LINK_DOWN;
    uint8_t tx_seq_ = 0;
    uint64_t tx_frames_ = 0, setpoints_ = 0, clamped_ = 0, ack_timeouts_ = 0;
    uint64_t last_hb_tx_ = 0, last_sp_tx_ = 0, last_stream_req_ = 0, link_since_ = 0;
    std::deque<Pending> pending_;
    // the command
    bool have_cmd_ = false; uint32_t cmd_seq_ = 0; uint64_t cmd_ms_ = 0;
    float cmd_v_ = 0, cmd_w_ = 0;      // clamped target
    float out_v_ = 0, out_w_ = 0;      // slewed output
    uint64_t estop_retry_ms_ = 0, zero_until_ms_ = 0;
    bool hold_on_return_ = false;      // the link went stale while we drove: HOLD when it returns
};

}  // namespace mavcore
