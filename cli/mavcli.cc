// mavcli: a MAVLink command line on mavcore (no Python on the AI-64). One poll()-driven thread, no busy loop:
// it sleeps in poll() until a byte arrives or the next deadline (our 1 Hz GCS heartbeat, an override frame, a
// retry, the timeout). Every subcommand prints JSON lines on stdout and ends with ONE result line
// {"cmd": ..., "ok": true|false, ..., "cpu_ms": .., "cpu_pct": ..} (the CLI's own CPU over its run).
//
// Three builds of this source, each with what the one before has (MAVCLI_LEVEL; cli/BUILD.bazel):
//   0  mavcli          READS ONLY: wait-heartbeat, param-get, monitor, session (param-get, status). The one for an image
//   1  mavcli_service  + mode, arm, disarm, param-set, estop, interval, monitor --request
//   2  mavcli_bench    + rc-override, session rc, and --force for arm and disarm
// The code of a higher level is not in the binary; its commands are refused before the link is opened.
//
//   mavcli SUBCOMMAND [args] [--endpoint serial:/dev/ttyRPMSG0] [--sysid 255] [--compid 190] [--target SYS]
//                             [--timeout S] [--quiet]
//   wait-heartbeat                       the autopilot's heartbeat: sysid, type, mode, armed, status
//   param-get NAME                       its value and type
//   param-set NAME VALUE                 set (in the parameter's own type), confirmed by the echo
//   mode NAME|NUMBER                     ArduRover modes (MANUAL, HOLD, GUIDED, AUTO, ...): ACK + heartbeat
//   arm [--force] / disarm [--force]     ACK + heartbeat; a refusal with its reason (STATUSTEXT / ACK)
//   rc-override CH=VAL,... --for S [--rate HZ] [--msgs A,B --max-rate HZ]   BENCH BUILD ONLY (MAVCLI_LEVEL 2,
//                                        target //cli:mavcli_bench): stream RC_CHANNELS_OVERRIDE, which imitates
//                                        the passenger's own input, then release the channels; checked against
//                                        RC_CHANNELS when the autopilot streams it; --msgs: those messages printed
//                                        DURING the stream (one link: the RPMsg tty cannot be shared by two processes)
//   estop                                force-disarm + HOLD, repeated until a later heartbeat shows both
//   session [--msgs A,B,..] [--max-rate HZ]   ONE process, one link, for scripts: commands as JSON lines on stdin,
//                                        results (with the command's "id") and messages as JSON lines on stdout:
//     {"id":1,"cmd":"param-get","name":"CRUISE_SPEED"}      {"id":2,"cmd":"param-set","name":..,"value":1.5}
//     {"id":3,"cmd":"mode","mode":"GUIDED"}                 {"id":4,"cmd":"arm"} / "disarm" (+ "force":true)
//     {"id":5,"cmd":"rc","ch":{"1":1500,"3":1900},"rate":20}   BENCH BUILD ONLY: stream until the next rc command
//     {"id":6,"cmd":"rc","ch":null}  stop sending (radio silent)   {"cmd":"rc","ch":{..},"release":true} sends
//                                        the release frames for those channels and stops
//     {"id":7,"cmd":"estop"}  {"id":8,"cmd":"status"}  {"cmd":"quit"}   optional "timeout" (s) per command
//     {"id":9,"cmd":"interval","msg":"SERVO_OUTPUT_RAW","hz":4}   ask the autopilot to stream a message
//     One command at a time (queued in order); rc, status and quit are immediate. stdin closing = quit after the
//     queue. Messages: --msgs (default HEARTBEAT,STATUSTEXT,ATTITUDE,SYS_STATUS), at most --max-rate per type.
//   monitor --for S [--msgs A,B,..] [--max-rate HZ] [--request HZ]   one JSON line per message, at most
//                                        max-rate per message type; --request asks the autopilot for them
// Endpoints (mavcore Transport): serial:DEV[:baud], tcp:host:port, udp:port, udpout:host:port.
// sysid 255 = ArduPilot's GCS id (MAV_GCS_SYSID): RC overrides are only taken from it, and its silence can be a GCS
// failsafe. So the reading build is 254 and refuses 255: nothing depends on whether it runs.
// Exit code: 0 ok, 1 the command failed / was refused / timed out, 2 usage or the endpoint.
#include <sys/resource.h>
#include <time.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <tuple>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <deque>
#include <fcntl.h>
#include <nlohmann/json.hpp>
#include <poll.h>
#include <unistd.h>

#include "mavcore/transport.hh"
#include "mavproto/mav_frame.hh"

#ifndef MAVCLI_LEVEL
#define MAVCLI_LEVEL 0
#endif

namespace {

constexpr int kLevel = MAVCLI_LEVEL;
const std::map<std::string, int> kNeeds = {   // the level of every command; what is not here is unknown
    {"wait-heartbeat", 0}, {"param-get", 0}, {"monitor", 0}, {"session", 0}, {"status", 0}, {"quit", 0},
    {"param-set", 1}, {"mode", 1}, {"arm", 1}, {"disarm", 1}, {"estop", 1}, {"interval", 1}, {"rc-override", 2}, {"rc", 2}};
const char* const kBuild[] = {"mavcli", "mavcli_service", "mavcli_bench"};
// empty: this build may do it
std::string refused(const std::string& cmd, bool force, bool request) {
    const auto it = kNeeds.find(cmd);
    const int need = std::max({it == kNeeds.end() ? 0 : it->second, force ? 2 : 0, request ? 1 : 0});
    return need <= kLevel ? std::string() : std::string("not in this build: needs ") + kBuild[need];
}

// ---- time, CPU, JSON ------------------------------------------------------------------------------------------
double now_s() { timespec t{}; clock_gettime(CLOCK_MONOTONIC, &t); return double(t.tv_sec) + t.tv_nsec * 1e-9; }
double cpu_ms() { rusage u{}; getrusage(RUSAGE_SELF, &u); return (u.ru_utime.tv_sec + u.ru_stime.tv_sec) * 1e3 + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e3; }
std::string jstr(const std::string& s) {
    std::string o = "\"";
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += char(c); }
        else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
        else o += char(c);
    }
    return o + "\"";
}
std::string cstr(const char* p, size_t n) { size_t k = 0; while (k < n && p[k]) ++k; return std::string(p, k); }
std::string num(double v) { if (!std::isfinite(v)) return "null"; char b[32]; std::snprintf(b, sizeof b, "%.6g", v); return b; }

// ---- names of the messages mavproto knows (the parser drops the others) ----
std::string msg_name(uint32_t id) { const mav::MsgInfo* m = mav::lookup(id); return m ? m->name : "MSG_" + std::to_string(id); }
#if MAVCLI_LEVEL >= 1
uint32_t msg_id(const std::string& n) { for (const auto& m : mav::kMsgs) if (n == m.name) return m.id; return UINT32_MAX; }
#endif

// ---- ArduRover ------------------------------------------------------------------------------------------------
const std::map<std::string, int> kModes = {{"MANUAL", 0}, {"ACRO", 1}, {"STEERING", 3}, {"HOLD", 4}, {"LOITER", 5},
    {"FOLLOW", 6}, {"SIMPLE", 7}, {"DOCK", 8}, {"CIRCLE", 9}, {"AUTO", 10}, {"RTL", 11}, {"SMART_RTL", 12}, {"GUIDED", 15},
    {"INITIALISING", 16}};
std::string mode_name(uint32_t m) { for (const auto& [n, v] : kModes) if (uint32_t(v) == m) return n; return std::to_string(m); }
const char* mav_result(int r) {
    static const char* n[] = {"ACCEPTED", "TEMPORARILY_REJECTED", "DENIED", "UNSUPPORTED", "FAILED", "IN_PROGRESS", "CANCELLED"};
    return r >= 0 && r < 7 ? n[r] : "UNKNOWN";
}
constexpr uint16_t kCmdSetMode = 176, kCmdArm = 400, kCmdMsgInterval = 511;
constexpr float kForce = 21196.0f;
constexpr uint8_t kArmedFlag = 128;   // MAV_MODE_FLAG_SAFETY_ARMED

// ---- the link: our heartbeat, the autopilot's state, frames in ----------------------------------------------
struct Link {
    mavcore::Transport tr;
    mav::Parser parser;
    uint8_t sysid = 255, compid = 190, seq = 0;
    int target = -1;                       // -1: the first autopilot heartbeat's sysid
    uint8_t tcomp = 1;
    std::optional<mav::Heartbeat> hb;      // the autopilot's last heartbeat
    double hb_time = 0, next_own_hb = 0;
    std::vector<std::string> statustexts;  // since the last clear
    uint64_t tx = 0, rx = 0;

    template <class M> bool send(const M& m) {
        uint8_t out[mav::kMaxFrame];
        const size_t n = mav::encode_msg(sysid, compid, seq++, m, out);
        ++tx; return tr.write(out, n);
    }
    void own_heartbeat(double t) {
        if (t < next_own_hb) return;
        mav::Heartbeat h; h.type = 6; h.autopilot = 8; h.base_mode = 0; h.custom_mode = 0; h.system_status = 4; h.mavlink_version = 3;
        send(h); next_own_hb = t + 1.0;
    }
    // waits for frames until `deadline` (or our next heartbeat), handing each to on_frame; returns false if
    // the transport closed. Sleeps in poll(): no busy loop (a tty that keeps reporting readable with no data
    // backs off).
    template <class F> bool pump(double deadline, F&& on_frame) {
        uint8_t buf[512]; int empty_fast = 0;
        for (;;) {
            const double t = now_s();
            own_heartbeat(t);
            if (t >= deadline) return true;
            const double until = std::min(deadline, next_own_hb);
            const int ms = std::max(0, int(std::ceil((until - t) * 1e3)));
            const double t0 = now_s();
            const int k = tr.read(buf, sizeof buf, ms);
            if (k < 0) return false;
            if (k == 0) {
                if (now_s() - t0 < 0.0005 && ms > 1 && ++empty_fast > 3) { timespec s{0, 5000000}; nanosleep(&s, nullptr); }
                continue;
            }
            empty_fast = 0;
            feed(buf, size_t(k), on_frame);
            return true;   // the caller re-checks its condition after every batch
        }
    }
    // bytes from the link: frames decoded, the autopilot's heartbeat and texts tracked, each frame to on_frame
    template <class F> void feed(const uint8_t* buf, size_t k, F&& on_frame) {
        parser.feed(buf, k, [&](const mav::Frame& f) {
            ++rx;
            if (f.msgid == mav::Heartbeat::ID) {
                mav::Heartbeat h; mav::decode(f, h);
                // an autopilot (not a GCS / onboard computer: type 6 GCS, 18 onboard controller; autopilot 8 = none)
                if (h.autopilot != 8 && h.type != 6 && h.type != 18 && (target < 0 || f.sysid == target)) {
                    if (target < 0) target = f.sysid;
                    tcomp = f.compid; hb = h; hb_time = now_s();
                }
            }
            if (f.msgid == mav::Statustext::ID && (target < 0 || f.sysid == target)) {
                mav::Statustext s; mav::decode(f, s); statustexts.push_back(cstr(s.text.data(), s.text.size()));
            }
            on_frame(f);
        });
    }
    bool armed() const { return hb && (hb->base_mode & kArmedFlag); }
};

struct Opts {
    std::string cmd, endpoint = "serial:/dev/ttyRPMSG0";
    std::vector<std::string> pos;
    double timeout = 5, for_s = 0, rate = 20, max_rate = 2, request = 0;
    bool force = false, quiet = false, msgs_given = false;
    std::string msgs = "RC_CHANNELS,SERVO_OUTPUT_RAW,STATUSTEXT,HEARTBEAT,SYS_STATUS,ATTITUDE";
    int sysid = kLevel == 0 ? 254 : 255, compid = 190, target = -1;
};

double t_start = 0, cpu_start = 0;
int finish(const Opts& o, Link& L, bool ok, const std::string& fields) {
    const double el = now_s() - t_start, cpu = cpu_ms() - cpu_start;
    std::printf("{\"cmd\": %s, \"ok\": %s%s%s, \"target\": %d, \"tx\": %llu, \"rx\": %llu, \"elapsed_s\": %.2f, \"cpu_ms\": %.1f, \"cpu_pct\": %.2f}\n",
                jstr(o.cmd).c_str(), ok ? "true" : "false", fields.empty() ? "" : ", ", fields.c_str(), L.target,
                (unsigned long long)L.tx, (unsigned long long)L.rx, el, cpu, el > 0 ? 100.0 * cpu / (el * 1e3) : 0.0);
    std::fflush(stdout);
    return ok ? 0 : 1;
}

// waits for the autopilot's heartbeat (needed by every command: the target)
bool wait_hb(Link& L, double deadline) {
    while (!L.hb && now_s() < deadline) if (!L.pump(deadline, [](const mav::Frame&) {})) return false;
    return bool(L.hb);
}

std::string hb_fields(const Link& L) {
    if (!L.hb) return "\"heartbeat\": null";
    return "\"mode\": " + jstr(mode_name(L.hb->custom_mode)) + ", \"armed\": " + (L.armed() ? "true" : "false") +
           ", \"system_status\": " + std::to_string(L.hb->system_status) + ", \"type\": " + std::to_string(L.hb->type) +
           ", \"autopilot\": " + std::to_string(L.hb->autopilot);
}

#if MAVCLI_LEVEL >= 1
// COMMAND_LONG with retries every second until its COMMAND_ACK; -1 = no ACK
int command(Link& L, uint16_t cmd, float p1, float p2, double deadline, float p3 = 0) {
    mav::CommandLong m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp; m.command = cmd;
    m.param1 = p1; m.param2 = p2; m.param3 = p3;
    int result = -1; double next = 0; int conf = 0;
    while (result < 0 && now_s() < deadline) {
        if (now_s() >= next) { m.confirmation = uint8_t(conf++); L.send(m); next = now_s() + 1.0; }
        if (!L.pump(std::min(deadline, next), [&](const mav::Frame& f) {
                mav::CommandAck a;
                if (mav::decode(f, a) && a.command == cmd && int(f.sysid) == L.target) result = a.result;
            })) break;
    }
    return result;
}

#endif
std::string param_id(const std::string& n) { return n.substr(0, 16); }

// PARAM_VALUE for NAME (PARAM_REQUEST_READ every second)
std::optional<mav::ParamValue> param_read(Link& L, const std::string& name, double deadline) {
    mav::ParamRequestRead r; r.target_system = uint8_t(L.target); r.target_component = L.tcomp; r.param_index = -1;
    std::memcpy(r.param_id.data(), param_id(name).c_str(), param_id(name).size());
    std::optional<mav::ParamValue> got; double next = 0;
    while (!got && now_s() < deadline) {
        if (now_s() >= next) { L.send(r); next = now_s() + 1.0; }
        if (!L.pump(std::min(deadline, next), [&](const mav::Frame& f) {
                mav::ParamValue v;
                if (mav::decode(f, v) && cstr(v.param_id.data(), 16) == param_id(name)) got = v;
            })) break;
    }
    return got;
}

// a parameter's float as its own type (PARAM_VALUE carries integers bit-cast in the float for some stacks;
// ArduPilot sends the value as a float: printed as a number)
std::string pv_fields(const mav::ParamValue& v) {
    return "\"name\": " + jstr(cstr(v.param_id.data(), 16)) + ", \"value\": " + num(v.param_value) + ", \"type\": " +
           std::to_string(v.param_type) + ", \"index\": " + std::to_string(v.param_index) + ", \"count\": " + std::to_string(v.param_count);
}

#if MAVCLI_LEVEL >= 1
std::string texts(const Link& L) {
    std::string s = "[";
    for (size_t i = 0; i < L.statustexts.size(); ++i) s += (i ? ", " : "") + jstr(L.statustexts[i]);
    return s + "]";
}

#endif
// ---- monitor: a JSON line per message ------------------------------------------------------------------------
std::string msg_json(const mav::Frame& f) {
    std::string j = "{\"msg\": ";
    char b[640];
    if (f.msgid == mav::Heartbeat::ID) { mav::Heartbeat m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"HEARTBEAT\", \"type\": %u, \"autopilot\": %u, \"mode\": %s, \"armed\": %s, \"system_status\": %u",
                      m.type, m.autopilot, jstr(mode_name(m.custom_mode)).c_str(), (m.base_mode & kArmedFlag) ? "true" : "false", m.system_status); }
    else if (f.msgid == mav::SysStatus::ID) { mav::SysStatus m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"SYS_STATUS\", \"load_pct\": %.1f, \"voltage_v\": %s, \"current_a\": %s, \"battery_pct\": %d, \"health\": %u, "
                      "\"drop_rate_comm\": %u, \"errors_comm\": %u", m.load / 10.0, num(m.voltage_battery == 0xFFFF ? NAN : m.voltage_battery / 1000.0).c_str(),
                      num(m.current_battery == -1 ? NAN : m.current_battery / 100.0).c_str(),
                      m.battery_remaining, m.onboard_control_sensors_health, m.drop_rate_comm, m.errors_comm); }
    else if (f.msgid == mav::Attitude::ID) { mav::Attitude m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"ATTITUDE\", \"roll_deg\": %.2f, \"pitch_deg\": %.2f, \"yaw_deg\": %.2f, \"rollspeed\": %.3f, \"pitchspeed\": %.3f, \"yawspeed\": %.3f",
                      m.roll * 57.29578, m.pitch * 57.29578, m.yaw * 57.29578, m.rollspeed, m.pitchspeed, m.yawspeed); }
    else if (f.msgid == mav::RcChannels::ID) { mav::RcChannels m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"RC_CHANNELS\", \"chancount\": %u, \"ch\": [%u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u], \"rssi\": %u",
                      m.chancount, m.chan1_raw, m.chan2_raw, m.chan3_raw, m.chan4_raw, m.chan5_raw, m.chan6_raw, m.chan7_raw, m.chan8_raw,
                      m.chan9_raw, m.chan10_raw, m.chan11_raw, m.chan12_raw, m.chan13_raw, m.chan14_raw, m.chan15_raw, m.chan16_raw,
                      m.chan17_raw, m.chan18_raw, m.rssi); }
    else if (f.msgid == mav::ServoOutputRaw::ID) { mav::ServoOutputRaw m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"SERVO_OUTPUT_RAW\", \"port\": %u, \"servo\": [%u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u, %u]",
                      m.port, m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw, m.servo5_raw, m.servo6_raw, m.servo7_raw, m.servo8_raw,
                      m.servo9_raw, m.servo10_raw, m.servo11_raw, m.servo12_raw, m.servo13_raw, m.servo14_raw, m.servo15_raw, m.servo16_raw); }
    else if (f.msgid == mav::Statustext::ID) { mav::Statustext m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"STATUSTEXT\", \"severity\": %u, \"text\": %s", m.severity, jstr(cstr(m.text.data(), m.text.size())).c_str()); }
    else if (f.msgid == mav::LocalPositionNed::ID) { mav::LocalPositionNed m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"LOCAL_POSITION_NED\", \"x\": %.3f, \"y\": %.3f, \"z\": %.3f, \"vx\": %.3f, \"vy\": %.3f, \"vz\": %.3f, \"time_boot_ms\": %u",
                      m.x, m.y, m.z, m.vx, m.vy, m.vz, m.time_boot_ms); }
    else if (f.msgid == mav::GlobalPositionInt::ID) { mav::GlobalPositionInt m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"GLOBAL_POSITION_INT\", \"lat\": %.7f, \"lon\": %.7f, \"alt_m\": %.3f, \"relative_alt_m\": %.3f, \"vx\": %.2f, \"vy\": %.2f, \"hdg_deg\": %.2f",
                      m.lat * 1e-7, m.lon * 1e-7, m.alt * 1e-3, m.relative_alt * 1e-3, m.vx * 0.01, m.vy * 0.01, m.hdg * 0.01); }
    else if (f.msgid == mav::CommandAck::ID) { mav::CommandAck m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"COMMAND_ACK\", \"command\": %u, \"result\": %s", m.command, jstr(mav_result(m.result)).c_str()); }
    else {
        std::snprintf(b, sizeof b, "%s, \"id\": %u, \"len\": %u", jstr(msg_name(f.msgid)).c_str(), f.msgid, f.len); }
    char tail[64]; std::snprintf(tail, sizeof tail, ", \"sysid\": %u, \"t\": %.3f}", f.sysid, now_s() - t_start);
    return j + b + tail;
}

struct Printer {
    std::set<std::string> want; bool all = false; double min_dt = 0; bool quiet = false;
    std::map<uint32_t, double> last; std::map<uint32_t, uint64_t> count;
    Printer(const std::string& msgs, double max_rate, bool q) : min_dt(max_rate > 0 ? 1.0 / max_rate : 0), quiet(q) {
        size_t p = 0;
        while (p <= msgs.size()) { const size_t e = msgs.find(',', p); want.insert(msgs.substr(p, e - p)); if (e == std::string::npos) break; p = e + 1; }
        all = want.count("ALL") > 0;
    }
    void operator()(const mav::Frame& f) {
        if (!all && !want.count(msg_name(f.msgid))) return;
        ++count[f.msgid];
        const double t = now_s();
        if (f.msgid != mav::Statustext::ID && last.count(f.msgid) && t - last[f.msgid] < min_dt) return;   // STATUSTEXT: every one
        last[f.msgid] = t;
        if (!quiet) std::printf("%s\n", msg_json(f).c_str());
    }
    std::string counts() const {
        std::string c = "\"counts\": {"; bool first = true;
        for (const auto& [id, n] : count) { c += std::string(first ? "" : ", ") + jstr(msg_name(id)) + ": " + std::to_string(n); first = false; }
        return c + "}";
    }
};

// ---- session: commands on stdin, results + messages on stdout, one link ------------------------------------------
int session(const Opts& o, Link& L) {
    using json = nlohmann::json;
    Printer show(o.msgs_given ? o.msgs : std::string("HEARTBEAT,STATUSTEXT,ATTITUDE,SYS_STATUS"), o.max_rate, false);
    fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
    std::string inbuf; bool stdin_open = true, quit = false;
    std::deque<json> queue;
    // the running command
    struct Op { json c; std::string cmd; double deadline = 0, next_tx = 0, wait_until = 0; int phase = 0, ack = -1; size_t texts0 = 0;
                std::optional<mav::ParamValue> pv; float want = 0; int mode = -1; };
    std::optional<Op> op;
    // the RC stream (bench build only: nothing else sets rc_on)
    bool rc_on = false; double rc_next = 0; uint64_t rc_sent = 0;
#if MAVCLI_LEVEL >= 2
    uint16_t ch[19] = {}; bool set[19] = {}; double rc_period = 0.05;
    auto rc_frame = [&](bool release) {
        mav::RcChannelsOverride m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp;
        uint16_t* f[19] = {nullptr, &m.chan1_raw, &m.chan2_raw, &m.chan3_raw, &m.chan4_raw, &m.chan5_raw, &m.chan6_raw, &m.chan7_raw, &m.chan8_raw,
                           &m.chan9_raw, &m.chan10_raw, &m.chan11_raw, &m.chan12_raw, &m.chan13_raw, &m.chan14_raw, &m.chan15_raw, &m.chan16_raw,
                           &m.chan17_raw, &m.chan18_raw};
        for (int c = 1; c <= 18; ++c) *f[c] = set[c] ? (release ? (c <= 8 ? 0 : 65534) : ch[c]) : (c <= 8 ? 65535 : 0);
        return m;
    };
#endif
    auto result = [&](const json& c, bool ok, json fields) {
        json r = {{"id", c.value("id", json(nullptr))}, {"cmd", c.value("cmd", "")}, {"ok", ok}};
        for (auto it = fields.begin(); it != fields.end(); ++it) r[it.key()] = it.value();
        std::printf("%s\n", r.dump().c_str());
    };
    auto hbj = [&]() -> json {
        if (!L.hb) return {{"heartbeat", nullptr}};
        return {{"mode", mode_name(L.hb->custom_mode)}, {"armed", L.armed()}, {"system_status", L.hb->system_status}};
    };
    auto texts_since = [&](size_t i0) { json a = json::array(); for (size_t i = i0; i < L.statustexts.size(); ++i) a.push_back(L.statustexts[i]); return a; };
    auto immediate = [&](const json& c) -> bool {           // true: handled here (not queued)
        const std::string cmd = c.value("cmd", "");
        if (cmd == "quit") { quit = true; result(c, true, json::object()); return true; }
        if (cmd == "status") { result(c, bool(L.hb), hbj()); return true; }
        const std::string no = refused(cmd, c.value("force", false), false);
        if (!no.empty()) { result(c, false, {{"error", no}}); return true; }
#if MAVCLI_LEVEL < 2
        return false;
#else
        if (cmd != "rc") return false;
        if (!c.contains("ch") || c["ch"].is_null()) { rc_on = false; result(c, true, {{"streaming", false}, {"sent", rc_sent}}); return true; }
        uint16_t nch[19] = {}; bool nset[19] = {};
        for (auto it = c["ch"].begin(); it != c["ch"].end(); ++it) {
            const int k = std::atoi(it.key().c_str()); const int v = it.value().is_number() ? it.value().get<int>() : -1;
            if (k < 1 || k > 18 || v < 800 || v > 2200) { result(c, false, {{"error", "bad channel/value " + it.key()}}); return true; }
            nch[k] = uint16_t(v); nset[k] = true;
        }
        std::memcpy(ch, nch, sizeof ch); std::memcpy(set, nset, sizeof set);
        if (c.value("release", false)) {
            const auto m = rc_frame(true); for (int i = 0; i < 3; ++i) L.send(m);
            rc_on = false; result(c, true, {{"released", true}, {"sent", rc_sent}}); return true;
        }
        const double rate = c.value("rate", 20.0);
        if (rate <= 0 || rate > 100) { result(c, false, {{"error", "rate must be in (0, 100]"}}); return true; }
        rc_period = 1.0 / rate; rc_on = true; rc_next = now_s();
        result(c, true, {{"streaming", true}, {"rate_hz", rate}});
        return true;
#endif
    };
#if MAVCLI_LEVEL >= 1
    auto send_cmd = [&](uint16_t cmd, float p1, float p2) {
        mav::CommandLong m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp; m.command = cmd; m.param1 = p1; m.param2 = p2; L.send(m);
    };
#endif
    auto param_req = [&](const std::string& name) {
        mav::ParamRequestRead r; r.target_system = uint8_t(L.target); r.target_component = L.tcomp; r.param_index = -1;
        std::memcpy(r.param_id.data(), param_id(name).c_str(), param_id(name).size()); L.send(r);
    };
    auto start = [&](json c) {
        Op n; n.c = c; n.cmd = c.value("cmd", ""); n.deadline = now_s() + c.value("timeout", o.timeout); n.texts0 = L.statustexts.size();
        static const std::set<std::string> known = {"param-get", "param-set", "mode", "arm", "disarm", "estop", "interval"};
#if MAVCLI_LEVEL >= 1
        if (n.cmd == "interval" && (msg_id(c.value("msg", "")) == UINT32_MAX || !(c.value("hz", 0.0) > 0))) {
            result(c, false, {{"error", "interval needs a known msg and hz > 0"}}); return;
        }
#endif
        if (!known.count(n.cmd)) { result(c, false, {{"error", "unknown command " + n.cmd}}); return; }
#if MAVCLI_LEVEL >= 1
        if (n.cmd == "mode") {
            std::string m = c.value("mode", ""); for (auto& ch_ : m) ch_ = char(std::toupper(static_cast<unsigned char>(ch_)));
            n.mode = kModes.count(m) ? kModes.at(m) : (!m.empty() && std::isdigit(static_cast<unsigned char>(m[0])) ? std::atoi(m.c_str()) : -1);
            if (n.mode < 0) { result(c, false, {{"error", "unknown mode " + c.value("mode", "")}}); return; }
        }
#endif
        if ((n.cmd == "param-get" || n.cmd == "param-set") && c.value("name", "").empty()) { result(c, false, {{"error", "no name"}}); return; }
#if MAVCLI_LEVEL >= 1
        if (n.cmd == "param-set") {
            if (!c.contains("value") || !c["value"].is_number()) { result(c, false, {{"error", "no numeric value"}}); return; }
            n.want = c["value"].get<float>();
        }
#endif
        op = n;
    };
    // a frame for the running command
    auto op_frame = [&](const mav::Frame& f) {
        if (!op) return;
        mav::ParamValue v; mav::CommandAck a;
        const std::string name = op->c.value("name", "");
        if (mav::decode(f, v) && int(f.sysid) == L.target && cstr(v.param_id.data(), 16) == param_id(name)) {
            if (op->cmd == "param-get") { result(op->c, true, {{"name", name}, {"value", v.param_value}, {"type", v.param_type}}); op.reset(); return; }
            if (op->cmd == "param-set") {
                if (op->phase == 0) { op->pv = v; op->phase = 1; op->next_tx = 0; }
                else if (std::fabs(v.param_value - op->want) <= 1e-6f * std::max(1.0f, std::fabs(op->want))) {
                    result(op->c, true, {{"name", name}, {"old", op->pv->param_value}, {"new", v.param_value}, {"type", v.param_type}}); op.reset(); return;
                }
            }
        }
        if (mav::decode(f, a) && int(f.sysid) == L.target && op->phase == 0 &&
            ((op->cmd == "mode" && a.command == kCmdSetMode) || ((op->cmd == "arm" || op->cmd == "disarm") && a.command == kCmdArm) ||
             (op->cmd == "interval" && a.command == kCmdMsgInterval))) {
            op->ack = a.result; op->phase = a.result == 0 ? 1 : 2; op->wait_until = now_s() + 0.5;
        }
    };
    // the running command's progress (sends, completion by heartbeat, timeout)
    auto op_tick = [&](double t) {
        if (!op) return;
        Op& p = *op;
        if (p.cmd == "param-get" || (p.cmd == "param-set" && p.phase == 0)) {
            if (t >= p.next_tx) { param_req(p.c.value("name", "")); p.next_tx = t + 1.0; }
        }
#if MAVCLI_LEVEL >= 1
        else if (p.cmd == "param-set") {
            if (t >= p.next_tx) {
                mav::ParamSet m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp; m.param_value = p.want; m.param_type = p.pv->param_type;
                const std::string n = param_id(p.c.value("name", "")); std::memcpy(m.param_id.data(), n.c_str(), n.size()); L.send(m); p.next_tx = t + 1.0;
            }
        } else if (p.cmd == "mode") {
            if (p.phase == 0 && t >= p.next_tx) { send_cmd(kCmdSetMode, 1.0f, float(p.mode)); p.next_tx = t + 1.0; }
            if (p.phase == 1 && L.hb && L.hb->custom_mode == uint32_t(p.mode)) { json r = {{"ack", mav_result(p.ack)}}; r.update(hbj()); result(p.c, true, r); op.reset(); return; }
        } else if (p.cmd == "arm" || p.cmd == "disarm") {
            const bool want = p.cmd == "arm";
            if (p.phase == 0 && t >= p.next_tx) { send_cmd(kCmdArm, want ? 1.0f : 0.0f, p.c.value("force", false) ? kForce : 0.0f); p.next_tx = t + 1.0; }
            if (p.phase == 1 && L.armed() == want) { json r = {{"ack", "ACCEPTED"}, {"reason", nullptr}}; r.update(hbj()); result(p.c, true, r); op.reset(); return; }
            if (p.phase == 2 && t >= p.wait_until) {
                std::string reason;
                for (size_t i = p.texts0; i < L.statustexts.size(); ++i) {
                    const auto& x = L.statustexts[i];
                    if (x.find("Arm") != std::string::npos || x.find("arm") != std::string::npos) reason += (reason.empty() ? "" : " | ") + x;
                }
                json r = {{"ack", mav_result(p.ack)}, {"reason", reason.empty() ? "no reason given" : reason}, {"statustext", texts_since(p.texts0)}};
                r.update(hbj()); result(p.c, false, r); op.reset(); return;
            }
        } else if (p.cmd == "interval") {
            if (p.phase == 0 && t >= p.next_tx) { send_cmd(kCmdMsgInterval, float(msg_id(p.c.value("msg", ""))), float(1e6 / p.c.value("hz", 1.0))); p.next_tx = t + 1.0; }
            if (p.phase > 0) { result(p.c, p.ack == 0, {{"ack", mav_result(p.ack)}}); op.reset(); return; }
        } else if (p.cmd == "estop") {
            if (p.phase == 0) { p.phase = 1; p.wait_until = t; }           // the first round: an earlier heartbeat proves nothing
            if (t >= p.next_tx) { send_cmd(kCmdArm, 0.0f, kForce); send_cmd(kCmdSetMode, 1.0f, float(kModes.at("HOLD"))); p.next_tx = t + 0.5; }
            if (L.hb_time > p.wait_until && !L.armed() && L.hb->custom_mode == uint32_t(kModes.at("HOLD"))) { json r = hbj(); result(p.c, true, r); op.reset(); return; }
        }
#endif
        if (op && p.cmd == "mode" && p.phase == 2) { json r = {{"ack", mav_result(p.ack)}, {"statustext", texts_since(p.texts0)}}; r.update(hbj()); result(p.c, false, r); op.reset(); return; }
        if (op && t >= p.deadline) {
            json r = {{"error", "timeout"}, {"ack", p.ack < 0 ? json(nullptr) : json(mav_result(p.ack))}, {"statustext", texts_since(p.texts0)}};
            r.update(hbj()); result(p.c, false, r); op.reset();
        }
    };
    uint8_t buf[512]; int empty_fast = 0;
    std::printf("%s\n", json({{"session", true}, {"target", L.target}, {"endpoint", o.endpoint}}).dump().c_str());
    while (!quit) {
        const double t = now_s();
        L.own_heartbeat(t);
#if MAVCLI_LEVEL >= 2
        if (rc_on && t >= rc_next) { L.send(rc_frame(false)); ++rc_sent; rc_next += rc_period; if (rc_next < t) rc_next = t + rc_period; }
#endif
        op_tick(t);
        if (!op && !queue.empty()) { json c = queue.front(); queue.pop_front(); start(c); op_tick(now_s()); }
        if (!stdin_open && !op && queue.empty()) break;
        // sleep until a byte (link or stdin) or the next deadline
        double until = std::min(L.next_own_hb, t + 0.25);
        if (rc_on) until = std::min(until, rc_next);
        if (op) until = std::min({until, op->next_tx > 0 ? op->next_tx : until, op->deadline});
        pollfd pf[2] = {{L.tr.fd(), POLLIN, 0}, {0, short(stdin_open ? POLLIN : 0), 0}};
        const int ms = std::max(0, int(std::ceil((until - now_s()) * 1e3)));
        const double t0 = now_s();
        const int r = ::poll(pf, stdin_open ? 2 : 1, ms);
        if (r < 0 && errno != EINTR) break;
        if (r > 0 && (pf[0].revents & (POLLIN | POLLHUP | POLLERR))) {
            const int k = L.tr.read(buf, sizeof buf, 0);
            if (k < 0) { std::printf("%s\n", json({{"session", false}, {"error", "the link closed"}}).dump().c_str()); return 1; }
            if (k == 0) { if (now_s() - t0 < 0.0005 && ++empty_fast > 3) { timespec sl{0, 5000000}; nanosleep(&sl, nullptr); } }
            else { empty_fast = 0; L.feed(buf, size_t(k), [&](const mav::Frame& f) { show(f); op_frame(f); }); }
        }
        if (stdin_open && r > 0 && (pf[1].revents & (POLLIN | POLLHUP | POLLERR))) {
            char b[4096]; const ssize_t n = ::read(0, b, sizeof b);
            if (n == 0) stdin_open = false;
            else if (n > 0) {
                inbuf.append(b, size_t(n)); size_t nl;
                while ((nl = inbuf.find('\n')) != std::string::npos) {
                    const std::string line = inbuf.substr(0, nl); inbuf.erase(0, nl + 1);
                    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
                    json c = json::parse(line, nullptr, false);
                    if (c.is_discarded() || !c.is_object() || !c.contains("cmd")) { std::printf("%s\n", json({{"ok", false}, {"error", "not a JSON command"}, {"line", line}}).dump().c_str()); continue; }
                    if (!immediate(c)) queue.push_back(c);
                }
            } else if (errno != EAGAIN && errno != EINTR) stdin_open = false;
        }
    }
    rc_on = false;                                       // ending: radio silent (no release unless asked)
    std::printf("%s\n", json({{"session", false}, {"tx", L.tx}, {"rx", L.rx}, {"rc_sent", rc_sent}, {"counts", json::parse("{" + show.counts().substr(show.counts().find('{') + 1))},
                             {"cpu_ms", cpu_ms() - cpu_start}, {"elapsed_s", now_s() - t_start}}).dump().c_str());
    return 0;
}

void usage() {
    std::fprintf(stderr,
        "mavcli SUBCOMMAND [args] [--endpoint serial:/dev/ttyRPMSG0] [--sysid %d] [--compid 190] [--target SYS] [--timeout S]\n"
        "  wait-heartbeat | param-get NAME\n"
#if MAVCLI_LEVEL >= 1
        "  param-set NAME VALUE | mode NAME | arm | disarm | estop\n"
#endif
#if MAVCLI_LEVEL >= 2
        "  arm --force | disarm --force\n"
        "  rc-override CH=VAL,... --for S [--rate HZ]   (bench build)\n"
#endif
        "  monitor --for S [--msgs A,B] [--max-rate HZ]%s\n"
        "  session [--msgs A,B] [--max-rate HZ]   (JSON commands on stdin; see the source header / cli/README.md)\n",
        Opts{}.sysid, kLevel >= 1 ? " [--request HZ]" : "");
}

}  // namespace

int main(int argc, char** argv) {
    t_start = now_s(); cpu_start = cpu_ms();
    setvbuf(stdout, nullptr, _IOLBF, 0);
    Opts o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&](double& d) { if (i + 1 >= argc) { usage(); std::exit(2); } d = std::atof(argv[++i]); };
        if (a == "--endpoint" && i + 1 < argc) o.endpoint = argv[++i];
        else if (a == "--sysid" && i + 1 < argc) o.sysid = std::atoi(argv[++i]);
        else if (a == "--compid" && i + 1 < argc) o.compid = std::atoi(argv[++i]);
        else if (a == "--target" && i + 1 < argc) o.target = std::atoi(argv[++i]);
        else if (a == "--timeout") val(o.timeout);
        else if (a == "--for") val(o.for_s);
        else if (a == "--rate") val(o.rate);
        else if (a == "--max-rate") val(o.max_rate);
        else if (a == "--request") val(o.request);
        else if (a == "--msgs" && i + 1 < argc) { o.msgs = argv[++i]; o.msgs_given = true; }
        else if (a == "--force") o.force = true;
        else if (a == "--quiet") o.quiet = true;
        else if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (a.rfind("--", 0) == 0) { std::fprintf(stderr, "unknown option %s\n", a.c_str()); usage(); return 2; }
        else if (o.cmd.empty()) o.cmd = a;
        else o.pos.push_back(a);
    }
    if (o.cmd.empty() || o.sysid < 1 || o.sysid > 255) { usage(); return 2; }
    const std::string no = refused(o.cmd, o.force, o.request > 0);          // before the link is opened
    if (!no.empty()) { std::printf("{\"cmd\": %s, \"ok\": false, \"error\": %s}\n", jstr(o.cmd).c_str(), jstr(no).c_str()); return 2; }
    if (kLevel == 0 && o.sysid == 255) { std::fprintf(stderr, "--sysid 255 is the ground station's: not in this build\n"); return 2; }
    Link L; L.sysid = uint8_t(o.sysid); L.compid = uint8_t(o.compid); L.target = o.target;
    std::string err;
    if (!L.tr.open(o.endpoint, &err)) { std::printf("{\"cmd\": %s, \"ok\": false, \"error\": %s}\n", jstr(o.cmd).c_str(), jstr("endpoint: " + err).c_str()); return 2; }
    const double deadline = now_s() + o.timeout;
    if (!wait_hb(L, deadline)) return finish(o, L, false, "\"error\": \"no autopilot heartbeat within the timeout\"");

    if (o.cmd == "wait-heartbeat") return finish(o, L, true, hb_fields(L));
    if (o.cmd == "session") return session(o, L);

    if (o.cmd == "param-get") {
        if (o.pos.size() != 1) { usage(); return 2; }
        const auto v = param_read(L, o.pos[0], deadline);
        return v ? finish(o, L, true, pv_fields(*v)) : finish(o, L, false, "\"name\": " + jstr(o.pos[0]) + ", \"error\": \"no PARAM_VALUE (unknown name?)\"");
    }
#if MAVCLI_LEVEL >= 1
    if (o.cmd == "param-set") {
        if (o.pos.size() != 2) { usage(); return 2; }
        const auto old = param_read(L, o.pos[0], deadline);
        if (!old) return finish(o, L, false, "\"name\": " + jstr(o.pos[0]) + ", \"error\": \"no PARAM_VALUE (unknown name?)\"");
        const float want = float(std::atof(o.pos[1].c_str()));
        mav::ParamSet s; s.target_system = uint8_t(L.target); s.target_component = L.tcomp; s.param_value = want; s.param_type = old->param_type;
        std::memcpy(s.param_id.data(), param_id(o.pos[0]).c_str(), param_id(o.pos[0]).size());
        std::optional<mav::ParamValue> echo; double next = 0;
        while (!echo && now_s() < deadline) {
            if (now_s() >= next) { L.send(s); next = now_s() + 1.0; }
            if (!L.pump(std::min(deadline, next), [&](const mav::Frame& f) {
                    mav::ParamValue v;
                    if (mav::decode(f, v) && cstr(v.param_id.data(), 16) == param_id(o.pos[0]) && std::fabs(v.param_value - want) <= 1e-6f * std::max(1.0f, std::fabs(want))) echo = v;
                })) break;
        }
        const std::string f = "\"name\": " + jstr(o.pos[0]) + ", \"old\": " + num(old->param_value) + ", \"new\": " + num(echo ? echo->param_value : NAN) + ", \"type\": " + std::to_string(old->param_type);
        return finish(o, L, bool(echo), f + (echo ? "" : ", \"error\": \"no confirming PARAM_VALUE (refused or out of range?)\""));
    }
    if (o.cmd == "mode") {
        if (o.pos.size() != 1) { usage(); return 2; }
        std::string n = o.pos[0]; for (auto& c : n) c = char(std::toupper(c));
        int m = -1;
        if (kModes.count(n)) m = kModes.at(n); else if (!n.empty() && std::isdigit(static_cast<unsigned char>(n[0]))) m = std::atoi(n.c_str());
        if (m < 0) { std::printf("{\"cmd\": \"mode\", \"ok\": false, \"error\": %s}\n", jstr("unknown mode " + o.pos[0]).c_str()); return 2; }
        L.statustexts.clear();
        const int r = command(L, kCmdSetMode, 1.0f, float(m), deadline);
        while (r == 0 && now_s() < deadline && !(L.hb && L.hb->custom_mode == uint32_t(m))) L.pump(deadline, [](const mav::Frame&) {});
        const bool ok = r == 0 && L.hb && L.hb->custom_mode == uint32_t(m);
        return finish(o, L, ok, "\"want\": " + jstr(mode_name(uint32_t(m))) + ", \"ack\": " + (r < 0 ? std::string("null") : jstr(mav_result(r))) + ", " +
                                hb_fields(L) + ", \"statustext\": " + texts(L));
    }
    if (o.cmd == "arm" || o.cmd == "disarm") {
        const bool want = o.cmd == "arm";
        L.statustexts.clear();
        const int r = command(L, kCmdArm, want ? 1.0f : 0.0f, o.force ? kForce : 0.0f, deadline);
        // the heartbeat must agree (ArduPilot ACKs, then arms on the next loop)
        while (r == 0 && now_s() < deadline && L.armed() != want) L.pump(deadline, [](const mav::Frame&) {});
        // a refusal's reason: ArduPilot sends it as STATUSTEXT ("PreArm: ...", "Arm: ...") just before the ACK;
        // wait a little more for late ones
        if (r != 0) { const double t = std::min(deadline, now_s() + 0.5); while (now_s() < t) L.pump(t, [](const mav::Frame&) {}); }
        const bool ok = r == 0 && L.armed() == want;
        std::string reason;
        for (const auto& s : L.statustexts) if (s.find("Arm") != std::string::npos || s.find("arm") != std::string::npos || s.find("PreArm") != std::string::npos) reason += (reason.empty() ? "" : " | ") + s;
        return finish(o, L, ok, "\"ack\": " + (r < 0 ? std::string("null") : jstr(mav_result(r))) + ", " + hb_fields(L) +
                                ", \"reason\": " + (ok ? std::string("null") : jstr(reason.empty() ? (r < 0 ? "no COMMAND_ACK" : "no reason given") : reason)) +
                                ", \"statustext\": " + texts(L));
    }
    if (o.cmd == "estop") {
        // as the connector's e-stop: force-disarm + HOLD together, every 0.5 s, until a heartbeat shows both
        L.statustexts.clear();
        double next = 0, first = 0; int sent = 0;                     // an earlier heartbeat proves nothing
        const auto done = [&] { return sent > 0 && L.hb_time > first && !L.armed() && L.hb->custom_mode == uint32_t(kModes.at("HOLD")); };
        while (!done() && now_s() < deadline) {
            if (now_s() >= next) {
                for (const auto& [c, p1, p2] : {std::tuple<uint16_t, float, float>{kCmdArm, 0.0f, kForce}, {kCmdSetMode, 1.0f, float(kModes.at("HOLD"))}}) {
                    mav::CommandLong m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp; m.command = c; m.param1 = p1; m.param2 = p2;
                    L.send(m);
                }
                if (sent++ == 0) first = now_s();
                next = now_s() + 0.5;
            }
            L.pump(std::min(deadline, next), [](const mav::Frame&) {});
        }
        return finish(o, L, done(), "\"rounds\": " + std::to_string(sent) + ", " + hb_fields(L) + ", \"statustext\": " + texts(L));
    }
#endif
#if MAVCLI_LEVEL >= 2
    if (o.cmd == "rc-override") {
        if (o.pos.size() != 1 || o.for_s <= 0 || o.rate <= 0 || o.rate > 100) { usage(); return 2; }
        // CH=VAL pairs, channels 1..18
        uint16_t ch[19] = {}; bool set[19] = {};
        size_t p = 0; const std::string& s = o.pos[0];
        while (p < s.size()) {
            const size_t e = s.find(',', p), q = s.find('=', p);
            if (q == std::string::npos || (e != std::string::npos && q > e)) { usage(); return 2; }
            const int c = std::atoi(s.substr(p, q - p).c_str()), v = std::atoi(s.substr(q + 1, e == std::string::npos ? std::string::npos : e - q - 1).c_str());
            if (c < 1 || c > 18 || v < 800 || v > 2200) { std::printf("{\"cmd\": \"rc-override\", \"ok\": false, \"error\": %s}\n", jstr("bad channel/value " + s.substr(p, e - p)).c_str()); return 2; }
            ch[c] = uint16_t(v); set[c] = true;
            if (e == std::string::npos) break;
            p = e + 1;
        }
        // unset channels: ch1-8 UINT16_MAX = ignore; ch9-18 0 = ignore. Release: ch1-8 0, ch9-18 UINT16_MAX-1
        auto frame = [&](bool release) {
            mav::RcChannelsOverride m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp;
            uint16_t* f[19] = {nullptr, &m.chan1_raw, &m.chan2_raw, &m.chan3_raw, &m.chan4_raw, &m.chan5_raw, &m.chan6_raw, &m.chan7_raw, &m.chan8_raw,
                               &m.chan9_raw, &m.chan10_raw, &m.chan11_raw, &m.chan12_raw, &m.chan13_raw, &m.chan14_raw, &m.chan15_raw, &m.chan16_raw,
                               &m.chan17_raw, &m.chan18_raw};
            for (int c = 1; c <= 18; ++c) *f[c] = set[c] ? (release ? (c <= 8 ? 0 : 65534) : ch[c]) : (c <= 8 ? 65535 : 0);
            return m;
        };
        const auto ov = frame(false);
        const double t_end = now_s() + o.for_s, period = 1.0 / o.rate;
        double next = now_s(); uint64_t sent = 0, rc_seen = 0, rc_match = 0; double cpu0 = cpu_ms(), t0 = now_s();
        Printer show(o.msgs, o.max_rate, o.quiet || !o.msgs_given);
        bool closed = false;
        while (now_s() < t_end && !closed) {
            if (now_s() >= next) { L.send(ov); ++sent; next += period; if (next < now_s()) next = now_s() + period; }
            closed = !L.pump(std::min(t_end, next), [&](const mav::Frame& f) {
                show(f);
                mav::RcChannels r;
                if (!mav::decode(f, r) || int(f.sysid) != L.target) return;
                ++rc_seen;
                const uint16_t got[19] = {0, r.chan1_raw, r.chan2_raw, r.chan3_raw, r.chan4_raw, r.chan5_raw, r.chan6_raw, r.chan7_raw, r.chan8_raw,
                                          r.chan9_raw, r.chan10_raw, r.chan11_raw, r.chan12_raw, r.chan13_raw, r.chan14_raw, r.chan15_raw, r.chan16_raw,
                                          r.chan17_raw, r.chan18_raw};
                bool all = true; for (int c = 1; c <= 18; ++c) if (set[c] && got[c] != ch[c]) all = false;
                rc_match += all;
            });
        }
        const double stream_s = now_s() - t0, stream_cpu = cpu_ms() - cpu0;
        const auto rel = frame(true);
        for (int i = 0; i < 3; ++i) { L.send(rel); const double t = now_s() + 0.05; L.pump(t, [](const mav::Frame&) {}); }
        char b[400];
        std::snprintf(b, sizeof b, "\"sent\": %llu, \"rate_hz\": %.2f, \"stream_s\": %.2f, \"stream_cpu_pct\": %.2f, \"rc_channels_seen\": %llu, "
                      "\"rc_channels_matching\": %llu, \"released\": true", (unsigned long long)sent, sent / std::max(1e-9, stream_s), stream_s,
                      100.0 * stream_cpu / std::max(1e-9, stream_s * 1e3), (unsigned long long)rc_seen, (unsigned long long)rc_match);
        // ok: the stream ran; if the autopilot streamed RC_CHANNELS, the override must have shown in it
        const bool ok = !closed && sent > 0 && (rc_seen == 0 || rc_match > 0);
        return finish(o, L, ok, std::string(b) + (o.msgs_given ? ", " + show.counts() : std::string()) + (rc_seen == 0 ? ", \"note\": \"no RC_CHANNELS seen: the override is not verified\"" : ""));
    }
#endif
    if (o.cmd == "monitor") {
        if (o.for_s <= 0) { usage(); return 2; }
        Printer show(o.msgs, o.max_rate, o.quiet);
#if MAVCLI_LEVEL >= 1
        if (o.request > 0)
            for (const auto& n : show.want) {
                const uint32_t id = msg_id(n);
                if (id != UINT32_MAX && n != "STATUSTEXT") command(L, kCmdMsgInterval, float(id), float(1e6 / o.request), std::min(deadline + o.timeout, now_s() + 2));
            }
#endif
        const double t_end = now_s() + o.for_s;
        bool closed = false;
        while (now_s() < t_end && !closed) closed = !L.pump(t_end, [&](const mav::Frame& f) { show(f); });
        const std::string c = show.counts();
        return finish(o, L, !closed, c);
    }
    usage();
    return 2;
}
