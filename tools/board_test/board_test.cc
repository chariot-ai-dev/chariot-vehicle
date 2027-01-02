// board_test: drives the simulated chair inside the controller's firmware (build variant `hil`) through the chair's processes, on the
// board itself, and takes those processes away while it drives. A test tool: no image and no package contains it.
#include <dirent.h>
#include <fcntl.h>
#include <grp.h>
#include <linux/rpmsg.h>
#include <linux/tipc.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

static const char kHelp[] = R"(board_test WHAT [--port DEV] [--limit S] [--release] [--sitl [--truth UDP-PORT]]

  dry      reads the state for 35 s. Sends no request, and the controller's port stays closed
  path     finds the position, then 10 m along a bend, and the stop at its end
  kills    while it drives, one after the other: motion killed, the connector (vehicle) killed, signals killed, Linux silent
           (everything that could send stands still at once, the radio too), the supervisor killed. For each: the time until the
           chair stands, and how far it went
  stop     the stop alone: DISENGAGE, HOLD, disarm. --release: a person's word that ends an e-stop

What it needs, and why
  - The user of the chair's processes: it kills them, and it writes to the controller's port.
  - Started with sudo it first opens the firmware's RPMsg channel `sim-state` (only root may make an endpoint), and then becomes that
    user for good. The channel tells the simulated chair's true speed and place, also while nothing of ours runs: `kills` does not
    start without it. The endpoint goes when the program ends, even if it is killed.

Before anything is sent it wants to see that the controller is the simulated one: only the `hil` firmware offers that channel.
It does two things that a person with a radio would do, as RC_CHANNELS_OVERRIDE on the controller's port, 10 times a second:
  - It releases the parking brake before each drive: in HOLD, armed, sticks in the middle, channel 7 off, on, off.
  - The chair has no compass: the controller knows its heading, and so its place, only after it has moved. So the sticks drive
    it along a curve first.
Every error, every failed step, a signal and the time limit (--limit, 420 s) end in the same stop. If this program is killed, the radio
is gone, and the controller stops the chair.

--sitl: the controller is the simulator sitl_hil on this machine. --truth: the UDP port of its ChairBridge (default 5769).

Exit status  0: all passed  1: something failed, and the chair stands disarmed in HOLD  2: not started  3: the stop was not confirmed
)";

namespace {

// ---- numbers
constexpr uint32_t kMavCtrl = 0xD07D2601, kWcTraj = 0xD07D2701, kWcArbiter = 0xD07D2703, kSupervisor = 0x80020001;   // TIPC addresses
constexpr uint32_t kManual = 0, kHold = 4, kGuided = 15;
constexpr double kFast = 1.6;       // m/s: the controller's own limit is 1.5
constexpr double kFar = 40;         // m from where it started
constexpr double kStands = 0.1;     // m/s, by the estimate: without a compass it creeps while the chair stands
constexpr double kTrulyStands = 0.03;
constexpr double kLate = 1.5;       // m: so far past the end it may stop
constexpr double kStandsIn = 4;     // s: it must stand so soon after something was taken away
constexpr double kQuiet = 2.3;      // s without a mode request after a release: the controller wants 2 s after a refused one

double mono() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return double(t.tv_sec) + 1e-9 * double(t.tv_nsec);
}
void nap(double s) { usleep(useconds_t(s * 1e6)); }

std::string text(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string text(const char* f, ...) {
    char b[1024];
    va_list a;
    va_start(a, f);
    vsnprintf(b, sizeof b, f, a);
    va_end(a);
    return b;
}

struct Stop { std::string why; };   // thrown: ends the run, by way of the stop

std::atomic<int> g_signal{0};

// ---- protobuf: as much as these messages need. The field numbers are those of the .proto files; check_fields.py compares them

struct Out {
    std::string b;
    void varint(uint64_t v) {
        for (; v > 127; v >>= 7) b += char(v | 128);
        b += char(v);
    }
    Out& u(int f, uint64_t v) { if (v) varint(uint64_t(f) << 3), varint(v); return *this; }
    Out& z(int f, int64_t v) { return u(f, uint64_t(v) << 1 ^ uint64_t(v >> 63)); }
    Out& f32(int f, float v) { varint(uint64_t(f) << 3 | 5); b.append(reinterpret_cast<const char*>(&v), 4); return *this; }
    Out& s(int f, const std::string& v) { varint(uint64_t(f) << 3 | 2); varint(v.size()); b += v; return *this; }
};

class In {
public:
    explicit In(const std::string& b) : p_(reinterpret_cast<const uint8_t*>(b.data())), end_(p_ + b.size()) {}
    int field = 0, wire = 0;
    uint64_t u = 0;                 // wire types 0, 1, 5
    std::string s;                  // wire type 2
    bool next() {
        uint64_t key;
        if (p_ >= end_ || !varint(key)) return false;
        field = int(key >> 3); wire = int(key & 7);
        u = 0;
        uint64_t n = wire == 1 ? 8 : 4;
        if (wire == 0) return varint(u);
        if (wire == 2 && !varint(n)) return false;
        if ((wire != 1 && wire != 2 && wire != 5) || n > uint64_t(end_ - p_)) return false;
        if (wire == 2) s.assign(reinterpret_cast<const char*>(p_), n); else memcpy(&u, p_, n);
        p_ += n;
        return true;
    }
    float f() const { float v; memcpy(&v, &u, 4); return v; }
    double d() const { double v; memcpy(&v, &u, 8); return v; }
private:
    bool varint(uint64_t& v) {
        v = 0;
        for (int i = 0; p_ < end_ && i < 64; i += 7) {
            const uint8_t c = *p_++;
            v |= uint64_t(c & 127) << i;
            if (c < 128) return true;
        }
        return false;
    }
    const uint8_t *p_, *end_;
};

struct State {                      // system.mavlink.MavState
    static constexpr const char* kName = "system_mavlink_MavState";
    uint32_t mode = 0, status = 0, ekf = 0, gps_fix = 0, sats = 0, channels = 0, hb_age = 0, brake = 0;
    bool armed = false, position = false;
    std::string mode_name;
    std::vector<uint32_t> rc;
    void take(In& i) {
        switch (i.field) {
        case 4: mode = uint32_t(i.u); break;
        case 5: mode_name = i.s; break;
        case 6: armed = i.u; break;
        case 7: status = uint32_t(i.u); break;
        case 8: ekf = uint32_t(i.u); break;
        case 9: position = i.u; break;
        case 21: gps_fix = uint32_t(i.u); break;
        case 22: sats = uint32_t(i.u); break;
        case 30: channels = uint32_t(i.u); break;
        case 31:
            if (i.wire == 2) { // packed
                for (size_t k = 0; k < i.s.size(); k++) {
                    uint32_t v = 0;
                    for (int sh = 0; k < i.s.size(); k++, sh += 7) {
                        v |= uint32_t(i.s[k] & 127) << sh;
                        if (!(i.s[k] & 128)) break;
                    }
                    rc.push_back(v);
                }
            } else rc.push_back(uint32_t(i.u));
            break;
        case 36: hb_age = uint32_t(i.u); break;
        case 44: brake = uint32_t(i.u); break;
        }
    }
};
constexpr uint32_t kBrakeSet = 1, kBrakeReleased = 2;

struct Health {                     // system.mavlink.MavHealth
    static constexpr const char* kName = "system_mavlink_MavHealth";
    uint32_t link = 0, drive = 0, stops = 0;
    uint64_t frames = 0, bad = 0, gaps = 0;
    void take(In& i) {
        switch (i.field) {
        case 2: link = uint32_t(i.u); break;
        case 3: drive = uint32_t(i.u); break;
        case 6: frames = i.u; break;
        case 7: bad = i.u; break;
        case 8: gaps = i.u; break;
        case 23: stops = uint32_t(i.u); break;
        }
    }
};
constexpr uint32_t kLinkUp = 2, kDriveYielded = 4;

struct Event {                      // system.mavlink.MavEvent
    static constexpr const char* kName = "system_mavlink_MavEvent";
    uint32_t kind = 0;
    std::string said;
    void take(In& i) { if (i.field == 2) kind = uint32_t(i.u); else if (i.field == 6) said = i.s; }
};
constexpr uint32_t kStatusText = 17;

struct Ego {                        // system.contracts.EgoState
    static constexpr const char* kName = "system_contracts_EgoState";
    double x = 0, y = 0, heading = 0;
    float v = 0;
    void take(In& i) {
        switch (i.field) {
        case 5: x = i.d(); break;
        case 6: y = i.d(); break;
        case 8: heading = i.d(); break;
        case 9: v = i.f(); break;
        }
    }
};

struct Arbiter {                    // system.wc.WcModeState
    static constexpr const char* kName = "system_wc_WcModeState";
    uint32_t mode = 0;
    void take(In& i) { if (i.field == 2) mode = uint32_t(i.u); }
};
const char* const kArbiter[] = {"MANUAL", "ENGAGING", "AUTO", "OVERRIDE", "ESTOP"};
enum { WC_MANUAL, WC_ENGAGING, WC_AUTO, WC_OVERRIDE, WC_ESTOP };

struct Lamps {                      // system.signals.SignalState
    static constexpr const char* kName = "system_signals_SignalState";
    bool stop = false;
    std::string why;
    void take(In& i) { if (i.field == 5) stop = i.u; else if (i.field == 13) why = i.s; }
};

struct Reply {                      // WcReply, WcTrajStatus, MavReply: ok or refuse, a reason, done
    bool ok = false, done = false;
    uint64_t first = 0;
    std::string reason;
};

struct Truth { double x = 0, y = 0, v = 0; };

// What came, and when
template <class T> class Box {
public:
    void put(const T& v) {
        std::lock_guard<std::mutex> l(m_);
        q_.emplace_back(mono(), v);
        n_++;
        if (q_.size() > 20000) q_.pop_front();
    }
    std::optional<T> last(double age = 1e9) const {
        std::lock_guard<std::mutex> l(m_);
        return !q_.empty() && mono() - q_.back().first < age ? std::optional<T>(q_.back().second) : std::nullopt;
    }
    std::vector<std::pair<double, T>> since(double t0) const {
        std::lock_guard<std::mutex> l(m_);
        size_t i = q_.size();
        while (i > 0 && q_[i - 1].first >= t0) i--;
        return {q_.begin() + long(i), q_.end()};
    }
    size_t count() const { std::lock_guard<std::mutex> l(m_); return n_; }
private:
    mutable std::mutex m_;
    std::deque<std::pair<double, T>> q_;
    size_t n_ = 0;
};

// ---- processes

std::string slurp(const std::string& path) {
    std::string s;
    if (FILE* f = fopen(path.c_str(), "re")) {
        char b[4096];
        for (size_t n; (n = fread(b, 1, sizeof b, f)) > 0;) s.append(b, n);
        fclose(f);
    }
    while (!s.empty() && (s.back() == '\n' || s.back() == '\0')) s.pop_back();
    return s;
}

std::vector<std::string> files(const std::string& dir) {
    std::vector<std::string> v;
    if (DIR* d = opendir(dir.c_str())) {
        while (const dirent* e = readdir(d)) if (e->d_name[0] != '.') v.emplace_back(e->d_name);
        closedir(d);
    }
    return v;
}

struct Proc { int pid = 0, parent = 0; std::string name; };
std::vector<Proc> processes() {
    std::vector<Proc> v;
    for (const auto& d : files("/proc")) {
        if (d[0] < '0' || d[0] > '9') continue;
        const std::string st = slurp("/proc/" + d + "/stat");
        const size_t a = st.find('('), b = st.rfind(')');
        char state;
        int parent;
        if (b == std::string::npos || sscanf(st.c_str() + b + 1, " %c %d", &state, &parent) != 2 || state == 'Z') continue;
        v.push_back({atoi(d.c_str()), parent, st.substr(a + 1, b - a - 1)});
    }
    return v;
}
// The program NAME that the supervisor started, or the supervisor; pid 0: none
Proc process(const std::string& name) {
    const auto all = processes();
    for (const auto& p : all) {
        if (p.name != name) continue;
        if (name == "supervisor") return p;
        for (const auto& q : all) if (q.pid == p.parent && q.name == "supervisor") return p;
    }
    return {};
}
// The supervisor and all below it: the supervisor first, so that it restarts nothing
std::vector<int> tree(int root) {
    std::vector<int> v{root};
    const auto all = processes();
    for (size_t i = 0; i < v.size(); i++) for (const auto& p : all) if (p.parent == v[i]) v.push_back(p.pid);
    return v;
}

// ---- the keeper: a second process that outlives this one by a moment. What must not stay behind: stopped processes, the endpoint

class Keeper {
public:
    void start(int endpoint) {
        int p[2];
        if (pipe2(p, O_CLOEXEC) != 0) throw Stop{"no pipe"};
        pid_ = fork();
        if (pid_ < 0) throw Stop{"no second process"};
        if (pid_ > 0) { close(p[0]); to_ = p[1]; return; }
        close(p[1]);
        setsid();
        for (int s : {SIGINT, SIGTERM, SIGHUP, SIGPIPE}) signal(s, SIG_IGN);
        std::vector<int> frozen;
        for (int pid; read(p[0], &pid, sizeof pid) == ssize_t(sizeof pid);) {
            if (pid > 0) frozen.push_back(pid); else thaw(frozen);
        }
        thaw(frozen);               // this is the end of the other one, whatever it was
        if (endpoint >= 0) {
            if (write(endpoint, "bye", 3) < 0) {}   // else the firmware sends for another second, and the kernel logs each packet
            ioctl(endpoint, RPMSG_DESTROY_EPT_IOCTL);
        }
        _exit(0);
    }
    void freeze(const std::vector<int>& pids) {
        for (int p : pids) tell(p);
        for (int p : pids) kill(p, SIGSTOP);
    }
    void thaw() { tell(0); }
    void finish() {
        if (pid_ <= 0) return;
        close(to_);
        waitpid(pid_, nullptr, 0);
        pid_ = 0;
    }
private:
    static void thaw(std::vector<int>& v) {
        for (auto i = v.rbegin(); i != v.rend(); ++i) kill(*i, SIGCONT);    // the supervisor last
        v.clear();
    }
    void tell(int pid) { if (write(to_, &pid, sizeof pid) != ssize_t(sizeof pid)) throw Stop{"the second process has gone"}; }
    int pid_ = 0, to_ = -1;
};

// ---- the true state

// The firmware's sim-state packet, version 1 (sim_state.c there), little endian as this machine
struct __attribute__((packed)) SimState {
    uint32_t magic; uint16_t version, flags; uint32_t seq, gtc_hz; uint64_t gtc, sim_us;
    double x, y; float yaw, v, w, dvdt, vl, vr; int32_t lat, lon, alt; float gyro[3], accel[3], dt;
};
static_assert(sizeof(SimState) == 112, "the packet of version 1");
constexpr uint32_t kSimMagic = 0x534d4953;

constexpr const char* kRpmsg = "/sys/bus/rpmsg/devices";
std::string sim_channel() {         // "virtio6.sim-state.-1.31" or ""
    for (const auto& n : files(kRpmsg)) if (n.find(".sim-state.") != std::string::npos) return n;
    return "";
}

// An endpoint of our own on the channel. The control device is found below the same virtio device: its number changes with the boot
int open_sim_state(const std::string& channel, std::string& why) {
    const std::string virt = "/" + channel.substr(0, channel.find('.')) + "/";
    const auto find = [&](bool control, const std::string& not_in) {
        std::string hit;
        for (const auto& n : files("/sys/class/rpmsg")) {
            if ((n.rfind("rpmsg_ctrl", 0) == 0) != control || (" " + not_in + " ").find(" " + n + " ") != std::string::npos) continue;
            char* real = realpath(("/sys/class/rpmsg/" + n).c_str(), nullptr);
            if (real && strstr(real, virt.c_str()) && (control || slurp("/sys/class/rpmsg/" + n + "/name") == "sim-state")) hit = n;
            free(real);
        }
        return hit;
    };
    const std::string ctrl = find(true, "");
    if (ctrl.empty()) { why = "no rpmsg_ctrl beside " + channel; return -1; }
    std::string before;
    for (const auto& n : files("/sys/class/rpmsg")) before += " " + n;
    const int c = open(("/dev/" + ctrl).c_str(), O_RDWR | O_CLOEXEC);
    rpmsg_endpoint_info info = {};
    strcpy(info.name, "sim-state");
    info.src = 0xFFFFFFFF;
    info.dst = uint32_t(atoi(channel.c_str() + channel.rfind('.') + 1));
    if (c < 0 || ioctl(c, RPMSG_CREATE_EPT_IOCTL, &info) != 0) {
        why = text("/dev/%s: %s", ctrl.c_str(), strerror(errno));
        if (c >= 0) close(c);
        return -1;
    }
    close(c);
    std::string dev;
    int fd = -1;
    for (int i = 0; i < 100 && fd < 0; i++) {       // the device file comes a moment later
        dev = find(false, before);
        if (!dev.empty()) fd = open(("/dev/" + dev).c_str(), O_RDWR | O_CLOEXEC | O_NONBLOCK);
        if (fd < 0) nap(0.02);
    }
    if (fd < 0) { why = "no device for the endpoint (" + dev + "): " + strerror(errno); return -1; }
    if (write(fd, "hello", 5) < 0) {                // the firmware sends to whoever wrote last
        why = text("/dev/%s: %s", dev.c_str(), strerror(errno));
        ioctl(fd, RPMSG_DESTROY_EPT_IOCTL);
        close(fd);
        return -1;
    }
    why = "/dev/" + dev + " by /dev/" + ctrl;
    return fd;
}

void read_sim_state(int fd, Box<Truth>& box) {
    for (double said = 0;;) {
        if (mono() - said > 0.25) { said = mono(); if (write(fd, "hello", 5) < 0) {} }      // one that is silent for a second gets nothing more
        pollfd p = {fd, POLLIN, 0};
        SimState s;
        if (poll(&p, 1, 1000) > 0 && read(fd, &s, sizeof s) == ssize_t(sizeof s) && s.magic == kSimMagic && s.version == 1)
            box.put({s.x, s.y, double(s.v)});
        else if (p.revents & (POLLERR | POLLHUP)) nap(0.1);
    }
}

// The simulator's: one line of JSON for each datagram to its ChairBridge
void ask_simulator(int port, Box<Truth>& box) {
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    sockaddr_in a = {};
    a.sin_family = AF_INET; a.sin_port = htons(uint16_t(port)); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) return;
    double lat0 = 0, lon0 = 0;
    for (;; nap(0.01)) {
        char b[1024];
        if (send(fd, " ", 1, 0) < 0) continue;
        pollfd p = {fd, POLLIN, 0};
        if (poll(&p, 1, 200) <= 0) continue;
        const ssize_t n = recv(fd, b, sizeof b - 1, 0);
        if (n <= 0) continue;
        b[n] = 0;
        const auto num = [&](const char* key) { const char* k = strstr(b, key); return k ? atof(k + strlen(key)) : NAN; };
        const double lat = num("\"lat\":"), lon = num("\"lon\":"), v = num("\"ahead\":");
        if (std::isnan(lat + lon + v)) continue;
        if (lat0 == 0) lat0 = lat, lon0 = lon;
        box.put({(lon - lon0) * 111319.5 * std::cos(lat0 * M_PI / 180), (lat - lat0) * 111319.5, v});
    }
}

// ---- Theia's messages over TIPC (TheiaMsgHeader.hh)

constexpr uint8_t kCast = 0x20, kCall = 0x21, kAnswer = 0x22;
struct __attribute__((packed)) Header {
    uint8_t bus = 2, kind = 0; uint16_t len = 0; uint64_t t_ns = 0; uint16_t service = 0, method = 0; uint32_t corr = 0; uint8_t rest[4] = {};
};
static_assert(sizeof(Header) == 24, "Theia's header");

uint16_t service_id(const std::string& name) {
    uint32_t h = 5381;
    for (unsigned char c : name) h = h * 33 + c;
    return uint16_t(h);
}
std::string frame(uint8_t kind, const std::string& name, const std::string& payload, uint32_t corr = 0) {
    Header h;
    timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    h.kind = kind; h.len = uint16_t(payload.size()); h.t_ns = uint64_t(t.tv_sec) * 1000000000u + uint64_t(t.tv_nsec);
    h.service = service_id(name); h.corr = corr;
    return std::string(reinterpret_cast<const char*>(&h), sizeof h) + payload;
}

// Calls nodes, and keeps what comes in the groups. Everything stays on this machine: others in the same TIPC cluster could have the
// same addresses.
class Theia {
public:
    Box<State> state; Box<Health> health; Box<Event> event; Box<Ego> ego; Box<Arbiter> arbiter; Box<Lamps> lamps;

    bool start(std::string& why) {
        const int s = socket(AF_TIPC, SOCK_RDM | SOCK_CLOEXEC, 0);
        sockaddr_tipc a = {};
        socklen_t n = sizeof a;
        if (s < 0 || getsockname(s, reinterpret_cast<sockaddr*>(&a), &n) != 0) { why = text("no TIPC: %s", strerror(errno)); return false; }
        here_ = a.addr.id.node;
        close(s);
        name_ = text("board_test-%d", getpid());
        std::thread([this] { beat(); }).detach();
        if (!join(why)) return false;
        std::thread([this] { listen(); }).detach();
        return true;
    }

    // Also after a new supervisor came: the old one's addresses are gone with it
    bool join(std::string& why) {
        std::lock_guard<std::mutex> l(m_);
        for (auto& g : groups_) close(g.fd);
        groups_.clear();
        generation_++;
        return join<State>(state, why) && join<Health>(health, why) && join<Event>(event, why) && join<Ego>(ego, why) &&
               join<Arbiter>(arbiter, why) && join<Lamps>(lamps, why);
    }

    void leave() {
        std::lock_guard<std::mutex> l(m_);
        for (auto& g : groups_) {
            std::string r;
            if (!call(kSupervisor, "system_supervisor_PgLeaveReq", "system_supervisor_ControlReply",
                      Out().s(1, name_).s(2, g.name).u(3, g.type).u(4, g.instance).b, 0.5, r)) return;
        }
    }

    // A connection of its own for each call: a killed process leaves none behind
    bool call(uint32_t node, const std::string& request, const std::string& reply, const std::string& payload, double timeout, std::string& out) {
        const double end = mono() + timeout;
        const uint32_t corr = ++corr_;
        do {
            const int s = connect_to(node);
            const std::string f = frame(kCall, request, payload, corr);
            if (s >= 0 && send(s, f.data(), f.size(), MSG_NOSIGNAL) == ssize_t(f.size())) {
                for (double left; (left = end - mono()) > 0;) {
                    pollfd p = {s, POLLIN, 0};
                    char b[65536];
                    if (poll(&p, 1, int(left * 1000) + 1) <= 0) break;
                    const ssize_t n = recv(s, b, sizeof b, 0);
                    Header h;
                    if (n < ssize_t(sizeof h)) break;
                    memcpy(&h, b, sizeof h);
                    if (h.kind == kAnswer && h.corr == corr && h.service == service_id(reply) && size_t(n) >= sizeof h + h.len) {
                        out.assign(b + sizeof h, h.len);
                        close(s);
                        return true;
                    }
                }
            }
            if (s >= 0) close(s);
            nap(0.05);
        } while (mono() < end);
        return false;
    }

private:
    struct Group { int fd; std::string name; uint32_t type, instance; std::function<void(const std::string&)> put; };

    template <class T> bool join(Box<T>& box, std::string& why) {
        std::string r;
        uint64_t status = 1, type = 0, instance = 0;
        if (!call(kSupervisor, "system_supervisor_PgJoinReq", "system_supervisor_PgJoinReply",
                  Out().s(1, name_).z(2, getpid()).s(3, T::kName).u(4, 1).b, 3, r)) { why = "the supervisor does not answer"; return false; }
        status = 0;                                 // proto3 leaves out a zero
        for (In i(r); i.next();) (i.field == 1 ? status : i.field == 2 ? type : instance) = i.u;
        const int s = socket(AF_TIPC, SOCK_RDM | SOCK_CLOEXEC, 0);
        sockaddr_tipc a = {};
        a.family = AF_TIPC; a.addrtype = TIPC_ADDR_NAMESEQ; a.scope = TIPC_NODE_SCOPE;
        a.addr.nameseq = {uint32_t(type), uint32_t(instance), uint32_t(instance)};
        if (status != 0 || type == 0 || bind(s, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) {
            why = std::string("the supervisor refused ") + T::kName;
            close(s);
            return false;
        }
        groups_.push_back({s, T::kName, uint32_t(type), uint32_t(instance), [&box](const std::string& b) {
            T m;
            for (In i(b); i.next();) m.take(i);
            box.put(m);
        }});
        return true;
    }

    int connect_to(uint32_t node) const {
        const int s = socket(AF_TIPC, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
        const int ms = 500;
        setsockopt(s, SOL_TIPC, TIPC_CONN_TIMEOUT, &ms, sizeof ms);
        const timeval half = {0, 500000};
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &half, sizeof half);
        sockaddr_tipc a = {};
        a.family = AF_TIPC; a.addrtype = TIPC_ADDR_NAME;
        a.addr.name.name = {node, 0};
        a.addr.name.domain = here_;
        if (connect(s, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0) return s;
        close(s);
        return -1;
    }

    void beat() {                                   // the supervisor drops a member that is silent for 3 s
        for (uint64_t seq = 1;; seq++, nap(1)) {
            const int s = connect_to(kSupervisor);
            if (s < 0) continue;
            const std::string n = "system_supervisor_HeartbeatReport";
            const std::string f = frame(kCast, n, Out().s(1, name_).z(2, getpid()).u(3, seq).u(4, uint64_t(mono() * 1e9)).b);
            (void)!send(s, f.data(), f.size(), MSG_NOSIGNAL);
            nap(0.02);
            close(s);
        }
    }

    void listen() {
        for (;;) {
            std::vector<pollfd> p;
            unsigned g;
            {
                std::lock_guard<std::mutex> l(m_);
                for (const auto& x : groups_) p.push_back({x.fd, POLLIN, 0});
                g = generation_;
            }
            if (p.empty()) { nap(0.02); continue; }
            if (poll(p.data(), p.size(), 50) <= 0) continue;
            std::lock_guard<std::mutex> l(m_);
            for (size_t i = 0; g == generation_ && i < p.size(); i++) {
                if (!(p[i].revents & POLLIN)) continue;
                char b[65536];
                const ssize_t n = recv(p[i].fd, b, sizeof b, MSG_DONTWAIT);
                Header h;
                if (n < ssize_t(sizeof h)) continue;
                memcpy(&h, b, sizeof h);
                if (h.service == service_id(groups_[i].name) && size_t(n) >= sizeof h + h.len) groups_[i].put(std::string(b + sizeof h, h.len));
            }
        }
    }

    std::mutex m_;
    std::vector<Group> groups_;
    unsigned generation_ = 0;
    std::atomic<uint32_t> corr_{0};
    uint32_t here_ = 0;
    std::string name_;
};

// ---- the controller's port, for writing only: what this program read, the connector would miss

// RC_CHANNELS_OVERRIDE as from a ground station (system 255), 10 times a second. A frame is one write(), and the kernel puts one
// write() after the other, so the connector's frames and these do not mix.
class Radio {
public:
    std::atomic<int> steer{1500}, throttle{1500}, release{1000};
    std::atomic<bool> on{true};
    std::atomic<double> good{mono()};

    bool start(const std::string& port, std::string& why) {
        fd_ = open(port.c_str(), O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0 || !isatty(fd_)) { why = port + ": " + (fd_ < 0 ? strerror(errno) : "no serial port"); return false; }
        std::thread([this] {
            for (;; nap(0.1)) {
                if (!on) continue;
                uint8_t p[18];
                const int ch[8] = {steer, 65535, throttle, 65535, 65535, 65535, release, 65535};   // 65535: left alone
                for (int i = 0; i < 8; i++) p[2 * i] = uint8_t(ch[i]), p[2 * i + 1] = uint8_t(ch[i] >> 8);
                p[16] = p[17] = 1;
                send(70, 124, p, sizeof p);
            }
        }).detach();
        return true;
    }
    void middle() { steer = throttle = 1500; release = 1000; }
    // COMMAND_LONG, past the connector: only for the stop, when the connector does not answer
    void command(uint16_t number, float p1, float p2) {
        uint8_t p[33] = {};
        memcpy(p, &p1, 4); memcpy(p + 4, &p2, 4); memcpy(p + 28, &number, 2);
        p[30] = p[31] = 1;
        send(76, 152, p, sizeof p);
    }

private:
    void send(uint8_t msg, uint8_t extra, const uint8_t* payload, uint8_t n) {
        std::lock_guard<std::mutex> l(m_);
        uint8_t f[64] = {0xFD, n, 0, 0, seq_++, 255, 190, msg, 0, 0};
        memcpy(f + 10, payload, n);
        uint16_t crc = 0xFFFF;
        const auto add = [&crc](uint8_t b) {
            uint8_t t = uint8_t(b ^ crc);
            t = uint8_t(t ^ (t << 4));
            crc = uint16_t((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
        };
        for (int i = 1; i < 10 + n; i++) add(f[i]);
        add(extra);
        f[10 + n] = uint8_t(crc); f[11 + n] = uint8_t(crc >> 8);
        const double end = mono() + 0.05;
        for (int at = 0, len = 12 + n; at < len;) {
            const ssize_t w = write(fd_, f + at, size_t(len - at));
            if (w > 0) at += int(w);
            else if (mono() > end) return;          // the ring is full
            else nap(0.002);
        }
        good = mono();
    }
    std::mutex m_;
    int fd_ = -1;
    uint8_t seq_ = 0;
};

// ---- the test

struct Args { std::string what, port = "/dev/ttyRPMSG0"; double limit = 420; bool release = false, sitl = false; int truth = 5769; };
const char* const kAll[] = {"vehicle", "motion", "signals"};

class Test {
public:
    Test(const Args& a, Theia& t, Box<Truth>& truth, Keeper& k) : a_(a), t_(t), truth_(truth), keeper_(k), end_(mono() + a.limit),
                                                                  sup_(process("supervisor").pid) {}
    int failed = 0;
    std::optional<Radio> radio;

    void dry() {
        const double t0 = mono();
        for (const char* n : kAll) { const Proc p = process(n); printf("      %-8s pid %d, child of %d\n", n, p.pid, p.parent); }
        printf("      the controller simulates the chair: %s\n", simulated().second.c_str());
        const size_t n0[] = {t_.ego.count(), t_.state.count(), t_.health.count(), t_.arbiter.count(), t_.lamps.count(), truth_.count()};
        wait([] { return false; }, 35);
        const double s = mono() - t0;
        printf("      %s\n", now().c_str());
        printf("      a second: EgoState %.1f, MavState %.1f, MavHealth %.1f, WcModeState %.1f, SignalState %.1f, sim-state %.1f\n",
               double(t_.ego.count() - n0[0]) / s, double(t_.state.count() - n0[1]) / s, double(t_.health.count() - n0[2]) / s,
               double(t_.arbiter.count() - n0[3]) / s, double(t_.lamps.count() - n0[4]) / s, double(truth_.count() - n0[5]) / s);
        const auto h = t_.health.last(1.5);
        const auto m = t_.state.last(1);
        if (h && m) printf("      EKF flags 0x%x; radio: %u channels; %llu frames in, %llu bad, %llu gaps; stops open %u\n", m->ekf, m->channels,
                           (unsigned long long)h->frames, (unsigned long long)h->bad, (unsigned long long)h->gaps, h->stops);
        for (const auto& w : heard(t0)) printf("      the controller says: %s\n", w.c_str());
        step("dry: nothing was sent to the chair", true);
        step("the three processes run, the link is up", up() && std::all_of(std::begin(kAll), std::end(kAll), [](const char* n) { return process(n).pid; }), now());
    }

    void ready() {
        const auto sim = simulated();
        step("the controller simulates the chair", sim.first, sim.second);
        step("three processes, children of the supervisor", sup_ && std::all_of(std::begin(kAll), std::end(kAll), [](const char* n) { return process(n).pid; }));
        bool ok = wait([&] { return up(); }, 15);
        const auto m = t_.state.last(1);
        step("link up, disarmed, nobody drives", ok && m && !m->armed && (mode() == WC_MANUAL || mode() == WC_OVERRIDE), now());
        if (a_.what == "kills") step("the true state comes, and it stands", wait([&] { return truth_.last(0.2) && standing(); }, 3), [&] { return speeds(); });
        const double t0 = mono();
        open_radio();
        blind_ = false;
        ok = wait([&] {                             // system_status 5: critical, as long as a failsafe is on
            const auto s = t_.state.last(1);
            return s && s->rc.size() > 2 && s->rc[0] == 1500 && s->rc[2] == 1500 && s->status < 5;
        }, 5);
        step("the controller has a radio, sticks in the middle", ok, text("after %.1f s; %s", took_, words(t0).c_str()));
    }

    // Without a compass: roll in MANUAL until the position is known
    void position() {
        if (state().position) {
            step("position known, stands", wait([&] { return standing(); }, 5), "no roll needed");
        } else {
            release();
            connector(1, kManual);
            step("MANUAL", wait([&] { return state().mode == kManual; }, 3), [&] { return now(); });
            // A curve at more than 1 m/s: the filter compares the turn of the measured speed with the gyros. Straight on, or slower,
            // it never finds the heading.
            radio->throttle = 1900; radio->steer = 1650;
            bool ok = wait([&] { return state().position; }, 15);
            const double s = took_;
            radio->middle();
            step("a curve by the sticks: position known", ok, text("after %.1f s", s));
            ok = wait([&] { return standing(); }, 8);
            connector(1, kHold);
            const bool held = wait([&] { return state().mode == kHold; }, 3);
            step("stands in HOLD", ok && held && state().position, now());
        }
        start_ = place();
    }

    void path() {
        const double h0 = t_.ego.last()->heading, t0 = mono();
        const double go = drive(10);
        const bool stood = wait([&] { return standing(); }, 30);
        const double way = gone(go), turn = std::remainder(t_.ego.last()->heading - h0, 2 * M_PI) * 180 / M_PI;
        const Reply st = ask(kWcTraj, "system_wc_WcEmpty", "system_wc_WcTrajStatus", "", 3, 2, 6);
        // 10 m on a circle of 5 m: 115 degrees
        step("10 m with a bend, and it stops at the end", stood && st.done && way > 9.5 && way < 10 + kLate && turn > 80 && turn < 130,
             text("%.2f m, so %.2f m past the end; turned %.0f degrees; %s", way, way - 10, turn, now().c_str()));
        double back = 0;
        for (const auto& p : truth_.since(t0)) back = std::min(back, p.second.v);
        if (truth_.last(1)) step("it never drives back", back > -0.01, text("slowest %.3f m/s", back));
        std::string lamp;
        for (const auto& l : t_.lamps.since(t0)) if (lamp.empty() && l.second.stop && l.second.why.find("slows") != std::string::npos) lamp = l.second.why;
        step("the stop lamp came on before the end", !lamp.empty(), lamp);
        arbiter(2);
        step("disengaged: HOLD", wait([&] { return state().mode == kHold; }, 3), [&] { return now(); });
    }

    void kills() {
        drive(60);
        const int motion = process("motion").pid;
        double t = take(motion);
        bool hold = wait([&] { return state().mode == kHold; }, 5);
        double h = took_;
        bool still = stands(t, "motion killed");
        bool back = restarted("motion", motion);
        step("motion killed: HOLD by the connector, stands", hold && still && back, text("HOLD after %.2f s; %s", h, result_.c_str()));
        step("it does not go on by itself", wait([&] { return mode() == WC_MANUAL; }, 5) && quiet(), [&] { return crept(); });

        drive(60);
        blind_ = true;                              // nobody tells the state until the process is back
        const int vehicle = process("vehicle").pid;
        t = take(vehicle);
        still = stands(t, "connector killed");
        back = restarted("vehicle", vehicle) && wait([&] { return up() && is_stopped(); }, 20);
        step("connector killed: the controller stops it", still && back, result_ + text("; seen in HOLD, disarmed after %.1f s", mono() - t));
        blind_ = false;
        step("it does not go on by itself", quiet() && !state().armed, [&] { return crept(); });
        const Reply r = arbiter(1);
        step("engage is refused until a person releases", !r.ok, r.reason);
        released_by_person();

        drive(60);
        const int signals = process("signals").pid;
        t = take(signals);
        back = restarted("signals", signals);
        wait([] { return false; }, 3);
        double slow = 9;
        for (const auto& p : truth_.since(t)) slow = std::min(slow, std::fabs(p.second.v));
        step("signals killed: the drive goes on", back && slow > 0.5 && mode() == WC_AUTO && t_.lamps.last(0.5), text("slowest %.2f m/s", slow));
        arbiter(2);
        step("disengaged: stands in HOLD", wait([&] { return state().mode == kHold && standing(); }, 8), [&] { return text("after %.1f s", took_); });

        drive(60);
        blind_ = lonely_ = true;
        radio->on = false;
        keeper_.freeze(tree(sup_));                 // no process of ours sends any more, and none knows
        t = mono();
        still = stands(t, "Linux silent");
        keeper_.thaw();
        radio->good = mono();
        radio->on = true;
        step("Linux silent, the radio too: it stands", still, result_);
        again("it is there again");

        drive(60);
        blind_ = lonely_ = true;
        const int old = sup_;
        t = take(old);
        still = stands(t, "supervisor killed");
        step("supervisor killed: it stands", still, result_);
        const bool came = wait([&] { return process("supervisor").pid && process("supervisor").pid != old; }, 60);
        step("a new supervisor", came, text("after %.1f s", mono() - t));
        sup_ = process("supervisor").pid;
        again("the chair's processes are there again");
        printf("\n      %-20s %10s %10s %10s\n", "taken away", "from m/s", "stands s", "way m");
        for (const auto& l : table_) printf("      %s\n", l.c_str());
        printf("\n");
    }

    // DISENGAGE, HOLD, disarm; and when the connector is silent, or does not show the effect, HOLD and disarm straight to the port.
    // True: a fresh state shows HOLD, disarmed.
    bool stop() {
        const double t0 = mono();
        stopping_ = true;
        if (radio) radio->middle();
        try { keeper_.thaw(); } catch (const Stop&) {}
        const auto direct = [&] {
            if (!radio) return;
            radio->command(176, 1, float(kHold));   // MAV_CMD_DO_SET_MODE
            radio->command(400, 0, 21196);          // MAV_CMD_COMPONENT_ARM_DISARM: disarm, forced
        };
        const auto shown = [&](double s) {
            const double end = mono() + s;
            while (!is_stopped() && mono() < end) nap(0.02);
            return is_stopped();
        };
        if (!t_.state.last(0.5)) direct();
        arbiter(2, 0.5);
        connector(1, kHold, 0.5);
        connector(3, 0, 0.5);
        bool ok = shown(1.5);
        for (int i = 0; i < 10 && !ok; i++) {
            direct();
            connector(6, 0, 0.5);                   // ESTOP
            std::string why;
            if (!t_.health.last(3)) t_.join(why);   // there may be a new supervisor
            ok = shown(1);
        }
        ask(kWcTraj, "system_wc_WcTrajCmd", "system_wc_WcTrajStatus", Out().s(1, "off").b, 0.5, 1);
        if (radio) radio->on = false;               // from here on the controller's radio failsafe stands
        printf("%s  %-50s after %.1f s; %s\n", ok ? "STOP" : "FAIL", ok ? "disengaged, HOLD, disarmed" : "THE STOP IS NOT CONFIRMED", mono() - t0, now().c_str());
        return ok;
    }

    void open_radio() {
        std::string why;
        radio.emplace();
        if (!radio->start(a_.port, why)) { radio.reset(); throw Stop{why}; }
    }
    std::string end_estop() { return arbiter(4).reason; }

    // Is the chair at the end of this port the one inside the firmware?
    std::pair<bool, std::string> simulated() const {
        if (a_.sitl) return {process_named("ardurover"), "the simulator on this machine"};
        const std::string c = sim_channel();
        return {!c.empty(), c.empty() ? "no RPMsg channel sim-state" : c};
    }

private:
    static bool process_named(const char* n) {
        for (const auto& p : processes()) if (p.name == n) return true;
        return false;
    }

    // With a wait inside: what is said about it must be made after it
    void step(const char* name, bool ok, const std::function<std::string()>& detail) { step(name, ok, detail()); }
    void step(const char* name, bool ok, const std::string& detail = "") {
        printf("%s  %-50s %s\n", ok ? "PASS" : "FAIL", name, detail.c_str());
        if (!ok) { failed++; throw Stop{"failed step"}; }
    }

    // ---- what it knows
    State state() const { const auto s = t_.state.last(1.5); return s ? *s : State(); }
    int mode() const { const auto m = t_.arbiter.last(1.5); return m ? int(m->mode) : -1; }
    bool up() const {
        const auto h = t_.health.last(1.5);
        return h && h->link == kLinkUp && t_.state.last(1) && mode() >= 0;
    }
    bool is_stopped() const {
        const auto m = t_.state.last(0.5);
        const auto h = t_.health.last(1.5);
        return m && h && h->link == kLinkUp && m->hb_age < 1500 && !m->armed && m->mode == kHold;
    }
    bool standing() const {
        const double t = mono();
        if (truth_.last(0.2)) {
            for (const auto& p : truth_.since(t - 0.4)) if (std::fabs(p.second.v) >= kTrulyStands) return false;
            return true;
        }
        const auto v = t_.ego.since(t - 0.6);
        return v.size() > 8 && std::all_of(v.begin(), v.end(), [](const auto& p) { return std::fabs(p.second.v) < kStands; });
    }
    double speed() const {
        if (const auto p = truth_.last(0.3)) return std::fabs(p->v);
        const auto e = t_.ego.last(0.5);
        return e ? std::fabs(double(e->v)) : NAN;
    }
    std::pair<double, double> place() const {
        if (const auto p = truth_.last()) return {p->x, p->y};
        const auto e = t_.ego.last();
        return e ? std::pair<double, double>{e->x, e->y} : std::pair<double, double>{NAN, NAN};
    }
    double gone(double t0) const {                  // m along the track since t0; of the estimate, steps below 3 cm do not count
        double way = 0, x = NAN, y = NAN;
        const auto add = [&](double a, double b, double least) {
            const double d = std::hypot(a - x, b - y);
            if (std::isnan(d)) x = a, y = b; else if (d > least) way += d, x = a, y = b;
        };
        if (truth_.last(1)) for (const auto& p : truth_.since(t0)) add(p.second.x, p.second.y, 0);
        else for (const auto& p : t_.ego.since(t0)) add(p.second.x, p.second.y, 0.03);
        return way;
    }
    std::string speeds() const { return text("%.2f m/s", speed()); }
    std::string now() const {
        const auto h = t_.health.last(1.5);
        const auto m = t_.state.last(1);
        const int a = mode();
        const char* arb = a < 0 || a > 4 ? "silent" : kArbiter[a];
        if (!h || !m) return text("the connector is silent; arbiter %s; %.2f m/s", arb, speed());
        static const char* const link[] = {"DOWN", "SYNC", "UP", "STALE"};
        static const char* const brake[] = {"unknown", "SET", "released"};
        return text("link %s, rover mode %s, %s, brake %s, position %s, GPS fix %u with %u, arbiter %s, %.2f m/s", link[h->link & 3], m->mode_name.c_str(),
                    m->armed ? "ARMED" : "disarmed", brake[std::min(m->brake, 2u) % 3], m->position ? "known" : "unknown", m->gps_fix, m->sats, arb, speed());
    }
    std::vector<std::string> heard(double t0) const {       // the controller's own words
        std::vector<std::string> v;
        for (const auto& e : t_.event.since(t0))
            if (e.second.kind == kStatusText && std::find(v.begin(), v.end(), e.second.said) == v.end()) v.push_back(e.second.said);
        return v;
    }
    std::string words(double t0) const {
        std::string s;
        for (const auto& w : heard(t0)) s += (s.empty() ? "" : "; ") + w;
        return s;
    }

    // ---- what must hold at any time
    void guard() {
        if (stopping_) return;
        if (g_signal) throw Stop{text("signal %d", g_signal.load())};
        if (mono() > end_) throw Stop{text("the time limit of %.0f s", a_.limit)};
        if (!lonely_ && slurp(text("/proc/%d/comm", sup_)) != "supervisor") throw Stop{"the supervisor has gone"};
        if (radio && radio->on && mono() - radio->good > 1) throw Stop{"the port takes nothing"};
        if (speed() > kFast) throw Stop{text("%.2f m/s is too fast", speed())};
        if (start_) {
            const auto p = place();
            const double d = std::hypot(p.first - start_->first, p.second - start_->second);
            if (d > kFar) throw Stop{text("%.0f m from the start", d)};
        }
        if (a_.what == "kills" && radio && !truth_.last(1)) throw Stop{"the true state does not come any more"};
        if (!blind_ && !up()) throw Stop{"link lost: " + now()};
    }
    bool wait(const std::function<bool()>& f, double timeout) {
        const double t0 = mono();
        for (;;) {
            guard();
            const bool ok = f();
            took_ = mono() - t0;
            if (ok || took_ > timeout) return ok;
            nap(0.01);
        }
    }

    // ---- what it asks for
    Reply ask(uint32_t node, const char* request, const char* reply, const std::string& payload, double timeout, int reason, int done = -1) {
        Reply r;
        std::string b;
        if (!t_.call(node, request, reply, payload, timeout, b)) {
            if (!stopping_) throw Stop{std::string("no answer to ") + request};
            r.reason = "no answer";
            return r;
        }
        for (In i(b); i.next();) {
            if (i.field == 1) r.first = i.u;
            else if (i.field == reason) r.reason = i.s;
            else if (i.field == done) r.done = i.u;
        }
        r.ok = r.first != 0;
        return r;
    }
    Reply arbiter(int kind, double timeout = 3) {   // 1 ENGAGE, 2 DISENGAGE, 4 RELEASE
        return ask(kWcArbiter, "system_wc_WcRequest", "system_wc_WcReply", Out().u(1, uint64_t(kind)).s(2, "board_test").b, timeout, 2);
    }
    Reply connector(int kind, uint32_t mode = 0, double timeout = 3) {      // 1 SET_MODE, 2 ARM, 3 DISARM, 6 ESTOP, 7 RELEASE
        return ask(kMavCtrl, "system_mavlink_MavRequest", "system_mavlink_MavReply", Out().u(1, uint64_t(kind)).u(2, mode).s(3, "board_test").b, timeout, 2);
    }

    // ---- the parts
    // As the person with the radio: armed, in HOLD, at rest, then the release switch off, on and off
    void release() {
        if (state().mode != kHold) connector(1, kHold);
        // The brake ended the last drive: the connector may have seen it before the arbiter asked for the end, and a yield stays
        // until somebody releases it. An e-stop is not released here: that takes `stop --release`.
        const auto h = t_.health.last(1);
        if (h && h->drive == kDriveYielded) connector(7);
        bool ok = wait([&] { return state().mode == kHold && standing(); }, 8);
        const double t0 = mono();
        std::string why;
        while (!state().armed && mono() - t0 < 30) {        // the controller's checks may need time after the radio came
            why = connector(2).reason;
            wait([&] { return state().armed; }, 2);
        }
        step("armed in HOLD, by the controller's own checks", ok && state().armed, text("after %.1f s; %s %s", mono() - t0, why.c_str(), state().armed ? "" : words(t0).c_str()));
        const double t1 = mono();
        for (int i = 0; i < 4; i++) {
            radio->middle();
            wait([] { return false; }, 0.7);
            radio->release = 2000;
            wait([] { return false; }, 1.0);
            radio->release = 1000;
            if (wait([&] { return state().brake == kBrakeReleased; }, 1)) break;
        }
        step("the radio releases the parking brake", state().brake == kBrakeReleased, text("after %.1f s; %s", mono() - t1, words(t1).c_str()));
        wait([] { return false; }, kQuiet);
    }

    // A bend of 5 m radius, to the left; engage; until it is at speed. Returns when it engaged
    double drive(float length) {
        constexpr float v = 0.8f;
        start_ = place();
        release();
        const Reply p = ask(kWcTraj, "system_wc_WcTrajCmd", "system_wc_WcTrajStatus", Out().s(1, "circle").f32(2, v).f32(3, 5).f32(4, length).b, 3, -1);
        if (!p.ok) throw Stop{"no path"};
        const double t0 = mono();
        const Reply r = arbiter(1);
        const bool ok = wait([&] { return mode() == WC_AUTO && speed() > 0.85 * double(v); }, 30);
        step("engaged, drives along a bend", ok && state().armed && state().mode == kGuided,
             text("after %.1f s; %s %s", took_, now().c_str(), ok ? "" : (r.reason + "; " + words(t0)).c_str()));
        return t0;
    }

    double take(int pid) {
        if (pid <= 0) throw Stop{"it does not run"};
        const double t = mono();
        if (kill(pid, SIGKILL) != 0) throw Stop{text("cannot kill %d: %s", pid, strerror(errno))};
        return t;
    }
    bool restarted(const char* name, int old) { return wait([&] { const int p = process(name).pid; return p && p != old; }, 15); }

    // The time until it stands for good, and the way, from the true state
    bool stands(double t, const char* what) {
        const double v0 = speed();
        const bool ok = wait([&] { return standing() && mono() - t > 0.5; }, 12);
        double stood = t;
        for (const auto& p : truth_.since(t)) if (std::fabs(p.second.v) >= kTrulyStands) stood = p.first;
        result_ = text("from %.2f m/s it %s after %.2f s, %.2f m on", v0, ok ? "stands" : "STILL DRIVES", stood - t, gone(t));
        table_.push_back(text("%-20s %10.2f %10.2f %10.2f%s", what, v0, stood - t, gone(t), ok ? "" : "  still drives"));
        return ok && stood - t < kStandsIn;
    }
    bool quiet() {
        const auto a = place();
        bool moved = false;
        wait([&] { moved |= speed() > kStands; return false; }, 5);
        const auto b = place();
        crept_ = std::hypot(b.first - a.first, b.second - a.second);
        return crept_ < 0.3 && !moved;
    }
    std::string crept() const { return text("%.2f m in 5 s; %s", crept_, now().c_str()); }

    void released_by_person() {
        arbiter(4);
        const bool ok = wait([&] { const auto h = t_.health.last(1); return mode() == WC_MANUAL && h && h->drive == 0; }, 5);
        step("released", ok, now());
    }
    // After everything was away: the processes come back, and nothing moves
    void again(const char* what) {
        const double t0 = mono();
        std::string why;
        bool ok = false;
        while (!ok && mono() - t0 < 60) ok = wait([&] { return up(); }, 3) || (t_.join(why) && wait([&] { return up(); }, 3));
        step(what, ok, text("after %.1f s; %s %s", mono() - t0, now().c_str(), why.c_str()));
        ok = quiet();
        blind_ = lonely_ = false;
        step("it does not go on by itself, and it holds", ok && state().mode == kHold && mode() != WC_AUTO, crept());
        if (mode() == WC_ESTOP || t_.health.last(1)->drive != 0) released_by_person();
    }

    const Args& a_;
    Theia& t_;
    Box<Truth>& truth_;
    Keeper& keeper_;
    double end_, took_ = 0, crept_ = 0;
    int sup_;
    bool blind_ = true, lonely_ = false, stopping_ = false;
    std::optional<std::pair<double, double>> start_;
    std::string result_;
    std::vector<std::string> table_;
};

// For good, and with its groups: one of them may open the port. Taken from the supervisor itself: no user database is asked.
bool become_user_of(int pid, std::string& why) {
    unsigned uid = 0, gid = 0;
    std::vector<gid_t> groups;
    const std::string st = slurp(text("/proc/%d/status", pid));
    const size_t u = st.find("\nUid:"), g = st.find("\nGid:"), s = st.find("\nGroups:");
    if (u == std::string::npos || g == std::string::npos || s == std::string::npos ||
        sscanf(st.c_str() + u, "\nUid: %u", &uid) != 1 || sscanf(st.c_str() + g, "\nGid: %u", &gid) != 1) { why = "no user"; return false; }
    for (const char* p = st.c_str() + s + 8; *p && *p != '\n';) {
        char* e;
        const unsigned long v = strtoul(p, &e, 10);
        if (e == p) break;
        groups.push_back(gid_t(v));
        for (p = e; *p == ' ' || *p == '\t'; p++) {}
    }
    if (setgroups(groups.size(), groups.data()) != 0 || setresgid(gid, gid, gid) != 0 || setresuid(uid, uid, uid) != 0 ||
        (uid != 0 && setuid(0) == 0)) { why = text("cannot become user %u", uid); return false; }
    return true;
}

int run(const Args& a) {
    const int sup = process("supervisor").pid;
    if (!sup) { printf("not started: no supervisor runs\n"); return 2; }
    static Box<Truth> truth;
    static Theia theia;
    static Keeper keeper;
    int fd = -1;
    std::string why;
    if (!a.sitl) {
        const std::string c = sim_channel();
        if (c.empty() && a.what != "stop" && a.what != "dry") { printf("not started: the controller does not say that it simulates the chair (no RPMsg channel sim-state)\n"); return 2; }
        if (!c.empty() && geteuid() == 0) {
            fd = open_sim_state(c, why);
            printf("      sim-state: %s\n", why.c_str());
        }
        if (fd < 0 && a.what == "kills") { printf("not started: kills needs the true state; start it with sudo (see --help)\n"); return 2; }
    }
    // the second process exists from here on: it takes the endpoint away
    try { keeper.start(fd); } catch (const Stop& s) { if (fd >= 0) ioctl(fd, RPMSG_DESTROY_EPT_IOCTL); printf("not started: %s\n", s.why.c_str()); return 2; }
    struct Finish { ~Finish() { keeper.finish(); } } finish;
    if (geteuid() == 0 && !a.sitl && !become_user_of(sup, why)) { printf("not started: %s\n", why.c_str()); return 2; }
    for (int s : {SIGTERM, SIGINT, SIGHUP}) signal(s, [](int n) { g_signal = n; });
    signal(SIGPIPE, SIG_IGN);
    if (a.sitl) std::thread([&a] { ask_simulator(a.truth, truth); }).detach();
    else if (fd >= 0) std::thread([fd] { read_sim_state(fd, truth); }).detach();
    if (!theia.start(why)) { printf("not started: %s\n", why.c_str()); if (a.what != "stop") return 2; }

    Test t(a, theia, truth, keeper);
    bool touched = a.what == "stop", ok = true;     // touched: something may have been sent, so the stop must follow
    try {
        if (a.what == "dry") t.dry();
        else if (a.what != "stop") {
            t.ready();
            touched = true;
            t.position();
            if (a.what == "path") t.path(); else t.kills();
        }
    } catch (const Stop& s) {
        t.failed = std::max(t.failed, 1);
        printf("      ended: %s\n", s.why.c_str());
    } catch (const std::exception& e) {             // whatever it is, the stop comes first
        t.failed++;
        printf("FAIL  no exception: %s\n", e.what());
    }
    if (touched || t.radio) {
        if (a.what == "stop") {
            try { t.open_radio(); t.radio->on = false; }    // the port for the stop's second try only
            catch (const Stop& s) { printf("      port: %s\n", s.why.c_str()); }
            nap(1);
        }
        ok = t.stop();
        if (ok && a.release && a.what == "stop") printf("      release: %s\n", t.end_estop().c_str());
    }
    theia.leave();
    if (t.failed) printf("FAILED: %d\n", t.failed); else printf("all steps passed\n");
    if (a.what != "dry" && !touched && !t.radio) { printf("not started, nothing was sent\n"); return 2; }
    return !ok ? 3 : t.failed ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    Args a;
    bool good = true;
    for (int i = 1; i < argc; i++) {
        const std::string s = argv[i];
        const bool more = i + 1 < argc;
        if (s == "--port" && more) a.port = argv[++i];
        else if (s == "--limit" && more) good &= (a.limit = atof(argv[++i])) > 0;
        else if (s == "--truth" && more) a.truth = atoi(argv[++i]);
        else if (s == "--release") a.release = true;
        else if (s == "--sitl") a.sitl = true;
        else if (a.what.empty() && (s == "dry" || s == "path" || s == "kills" || s == "stop")) a.what = s;
        else good = false;
    }
    if (!good || a.what.empty()) { fputs(kHelp, stdout); return 2; }
    const int rc = run(a);
    fflush(stdout);
    _exit(rc);                                      // the threads just end
}
