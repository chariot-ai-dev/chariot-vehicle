// mavcli: a MAVLink command line on mavcore (no Python on the AI-64). One poll()-driven thread, no busy loop:
// it sleeps in poll() until a byte arrives or the next deadline (our 1 Hz GCS heartbeat, an override frame, a
// retry, the timeout). Every subcommand prints JSON lines on stdout and ends with ONE result line
// {"cmd": ..., "ok": true|false, ..., "cpu_ms": .., "cpu_pct": ..} (the CLI's own CPU over its run).
//
//   mavcli SUBCOMMAND [args] [--endpoint serial:/dev/ttyRPMSG0] [--sysid 255] [--compid 190] [--target SYS]
//                             [--timeout S] [--quiet]
//   wait-heartbeat                       the autopilot's heartbeat: sysid, type, mode, armed, status
//   param-get NAME                       its value and type
//   param-set NAME VALUE                 set (in the parameter's own type), confirmed by the echo
//   mode NAME|NUMBER                     ArduRover modes (MANUAL, HOLD, GUIDED, AUTO, ...): ACK + heartbeat
//   arm [--force] / disarm [--force]     ACK + heartbeat; a refusal with its reason (STATUSTEXT / ACK)
//   rc-override CH=VAL,... --for S [--rate HZ] [--msgs A,B --max-rate HZ]   stream RC_CHANNELS_OVERRIDE, then
//                                        release the channels; checked against RC_CHANNELS when the autopilot
//                                        streams it; --msgs: those messages printed DURING the stream (one link:
//                                        the RPMsg tty cannot be shared by two processes)
//   estop                                force-disarm + HOLD, repeated until a heartbeat shows both
//   monitor --for S [--msgs A,B,..] [--max-rate HZ] [--request HZ]   one JSON line per message, at most
//                                        max-rate per message type; --request asks the autopilot for them
// Endpoints (mavcore Transport): serial:DEV[:baud], tcp:host:port, udp:port, udpout:host:port.
// sysid 255 = ArduPilot's SYSID_MYGCS default: RC overrides are only taken from that GCS id.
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

#include "mavcore/transport.hh"
#include "mavproto/mav_frame.hh"

namespace {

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
uint32_t msg_id(const std::string& n) { for (const auto& m : mav::kMsgs) if (n == m.name) return m.id; return UINT32_MAX; }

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
            parser.feed(buf, size_t(k), [&](const mav::Frame& f) {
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
            return true;   // the caller re-checks its condition after every batch
        }
    }
    bool armed() const { return hb && (hb->base_mode & kArmedFlag); }
};

struct Opts {
    std::string cmd, endpoint = "serial:/dev/ttyRPMSG0";
    std::vector<std::string> pos;
    double timeout = 5, for_s = 0, rate = 20, max_rate = 2, request = 0;
    bool force = false, quiet = false, msgs_given = false;
    std::string msgs = "RC_CHANNELS,SERVO_OUTPUT_RAW,STATUSTEXT,HEARTBEAT,SYS_STATUS,ATTITUDE";
    int sysid = 255, compid = 190, target = -1;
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

std::string texts(const Link& L) {
    std::string s = "[";
    for (size_t i = 0; i < L.statustexts.size(); ++i) s += (i ? ", " : "") + jstr(L.statustexts[i]);
    return s + "]";
}

// ---- monitor: a JSON line per message ------------------------------------------------------------------------
std::string msg_json(const mav::Frame& f) {
    std::string j = "{\"msg\": ";
    char b[640];
    if (f.msgid == mav::Heartbeat::ID) { mav::Heartbeat m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"HEARTBEAT\", \"type\": %u, \"autopilot\": %u, \"mode\": %s, \"armed\": %s, \"system_status\": %u",
                      m.type, m.autopilot, jstr(mode_name(m.custom_mode)).c_str(), (m.base_mode & kArmedFlag) ? "true" : "false", m.system_status); }
    else if (f.msgid == mav::SysStatus::ID) { mav::SysStatus m; mav::decode(f, m);
        std::snprintf(b, sizeof b, "\"SYS_STATUS\", \"load_pct\": %.1f, \"voltage_v\": %.3f, \"current_a\": %.2f, \"battery_pct\": %d, \"health\": %u, "
                      "\"drop_rate_comm\": %u, \"errors_comm\": %u", m.load / 10.0, m.voltage_battery / 1000.0, m.current_battery / 100.0,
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

void usage() {
    std::fprintf(stderr,
        "mavcli SUBCOMMAND [args] [--endpoint serial:/dev/ttyRPMSG0] [--sysid 255] [--compid 190] [--target SYS] [--timeout S]\n"
        "  wait-heartbeat | param-get NAME | param-set NAME VALUE | mode NAME | arm [--force] | disarm [--force] | estop\n"
        "  rc-override CH=VAL,... --for S [--rate HZ] | monitor --for S [--msgs A,B] [--max-rate HZ] [--request HZ]\n");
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
    Link L; L.sysid = uint8_t(o.sysid); L.compid = uint8_t(o.compid); L.target = o.target;
    std::string err;
    if (!L.tr.open(o.endpoint, &err)) { std::printf("{\"cmd\": %s, \"ok\": false, \"error\": %s}\n", jstr(o.cmd).c_str(), jstr("endpoint: " + err).c_str()); return 2; }
    const double deadline = now_s() + o.timeout;
    if (!wait_hb(L, deadline)) return finish(o, L, false, "\"error\": \"no autopilot heartbeat within the timeout\"");

    if (o.cmd == "wait-heartbeat") return finish(o, L, true, hb_fields(L));

    if (o.cmd == "param-get") {
        if (o.pos.size() != 1) { usage(); return 2; }
        const auto v = param_read(L, o.pos[0], deadline);
        return v ? finish(o, L, true, pv_fields(*v)) : finish(o, L, false, "\"name\": " + jstr(o.pos[0]) + ", \"error\": \"no PARAM_VALUE (unknown name?)\"");
    }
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
        double next = 0; int sent = 0;
        const auto done = [&] { return L.hb && !L.armed() && L.hb->custom_mode == uint32_t(kModes.at("HOLD")); };
        while (!done() && now_s() < deadline) {
            if (now_s() >= next) {
                for (const auto& [c, p1, p2] : {std::tuple<uint16_t, float, float>{kCmdArm, 0.0f, kForce}, {kCmdSetMode, 1.0f, float(kModes.at("HOLD"))}}) {
                    mav::CommandLong m; m.target_system = uint8_t(L.target); m.target_component = L.tcomp; m.command = c; m.param1 = p1; m.param2 = p2;
                    L.send(m);
                }
                ++sent; next = now_s() + 0.5;
            }
            L.pump(std::min(deadline, next), [](const mav::Frame&) {});
        }
        return finish(o, L, done(), "\"rounds\": " + std::to_string(sent) + ", " + hb_fields(L) + ", \"statustext\": " + texts(L));
    }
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
    if (o.cmd == "monitor") {
        if (o.for_s <= 0) { usage(); return 2; }
        Printer show(o.msgs, o.max_rate, o.quiet);
        if (o.request > 0)
            for (const auto& n : show.want) {
                const uint32_t id = msg_id(n);
                if (id != UINT32_MAX && n != "STATUSTEXT") command(L, kCmdMsgInterval, float(id), float(1e6 / o.request), std::min(deadline + o.timeout, now_s() + 2));
            }
        const double t_end = now_s() + o.for_s;
        bool closed = false;
        while (now_s() < t_end && !closed) closed = !L.pump(t_end, [&](const mav::Frame& f) { show(f); });
        const std::string c = show.counts();
        return finish(o, L, !closed, c);
    }
    usage();
    return 2;
}
