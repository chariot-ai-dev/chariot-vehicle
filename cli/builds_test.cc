// builds_test: what each build of mavcli can send. Every binary talks to a scripted autopilot on a TCP port of this
// host, which records the frames it gets: mavcli only heartbeats and parameter requests, mavcli_service the
// commands, mavcli_bench also overrides and forced ones (so the check itself can fail).
//   builds_test <mavcli> <mavcli_service> <mavcli_bench>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <map>
#include <string>
#include <vector>

#include "mavproto/mav_frame.hh"
#include "test/check.hh"

namespace {

std::string g_mavcli, g_service, g_bench;

struct Result {
    int rc = -1; std::string out; std::map<uint32_t, int> n; int commands = 0, forced = 0, sysid = -1;
    int got(uint32_t id) const { const auto i = n.find(id); return i == n.end() ? 0 : i->second; }
    int others() const { int k = 0; for (auto& [id, c] : n) if (id != mav::Heartbeat::ID && id != mav::ParamRequestRead::ID) k += c; return k; }
};

// runs `bin args... --endpoint tcp:127.0.0.1:<port>` against an autopilot that sends heartbeats, answers a parameter
// request and counts what it receives; `input` goes to its stdin
Result run(const std::string& bin, std::vector<std::string> args, const std::string& input = "") {
    Result r;
    const int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t al = sizeof a;
    if (srv < 0 || ::bind(srv, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || ::listen(srv, 1) != 0 ||
        ::getsockname(srv, reinterpret_cast<sockaddr*>(&a), &al) != 0) return r;
    args.insert(args.begin(), bin);
    args.push_back("--endpoint"); args.push_back("tcp:127.0.0.1:" + std::to_string(ntohs(a.sin_port)));
    int in[2], out[2];
    if (::pipe(in) != 0 || ::pipe(out) != 0) return r;
    const pid_t pid = ::fork();
    if (pid == 0) {
        ::dup2(in[0], 0); ::dup2(out[1], 1);
        for (int fd : {in[0], in[1], out[0], out[1], srv}) ::close(fd);
        std::vector<char*> v; for (auto& s : args) v.push_back(s.data()); v.push_back(nullptr);
        ::execv(v[0], v.data()); ::_exit(127);
    }
    ::close(in[0]); ::close(out[1]);
    if (!input.empty() && ::write(in[1], input.data(), input.size()) != ssize_t(input.size())) return r;
    ::close(in[1]);                                                    // a session ends after its queue
    int link = -1; mav::Parser parser; uint8_t seq = 0;
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now(); auto next_hb = t0;
    bool open = true;
    while (open && clock::now() - t0 < std::chrono::seconds(20)) {
        pollfd p[2] = {{out[0], POLLIN, 0}, {link < 0 ? srv : link, POLLIN, 0}};
        ::poll(p, 2, 50);
        char b[4096];
        if (p[0].revents) { const ssize_t n = ::read(out[0], b, sizeof b); if (n > 0) r.out.append(b, size_t(n)); else open = false; }
        if (p[1].revents) {
            if (link < 0) link = ::accept(srv, nullptr, nullptr);
            else {
                const ssize_t n = ::read(link, b, sizeof b);
                if (n > 0) parser.feed(reinterpret_cast<uint8_t*>(b), size_t(n), [&](const mav::Frame& f) {
                    ++r.n[f.msgid]; r.sysid = f.sysid;
                    mav::CommandLong c;
                    if (mav::decode(f, c)) { ++r.commands; r.forced += c.command == 400 && c.param2 == 21196.0f; }
                    mav::ParamRequestRead q;
                    if (!mav::decode(f, q)) return;
                    mav::ParamValue v; v.param_id = q.param_id; v.param_value = 1.5f; v.param_type = 9;
                    uint8_t o[mav::kMaxFrame]; (void)!::send(link, o, mav::encode_msg(1, 1, seq++, v, o), MSG_NOSIGNAL); });
                else break;
            }
        }
        if (link >= 0 && clock::now() >= next_hb) {
            mav::Heartbeat hb; hb.type = 10; hb.autopilot = 3; hb.custom_mode = 4; hb.system_status = 4; hb.mavlink_version = 3;
            uint8_t f[mav::kMaxFrame]; const size_t n = mav::encode_msg(1, 1, seq++, hb, f);
            (void)!::send(link, f, n, MSG_NOSIGNAL); next_hb = clock::now() + std::chrono::milliseconds(200);
        }
    }
    char b[4096]; pollfd p{out[0], POLLIN, 0};
    while (open && ::poll(&p, 1, 3000) > 0) { const ssize_t n = ::read(out[0], b, sizeof b); if (n <= 0) break; r.out.append(b, size_t(n)); }
    if (link >= 0) ::close(link);
    ::close(srv); ::close(out[0]);
    int st = 0; ::waitpid(pid, &st, 0); r.rc = WIFEXITED(st) ? WEXITSTATUS(st) : -2;
    return r;
}

bool has(const Result& r, const char* s) { return r.out.find(s) != std::string::npos; }

const std::vector<std::vector<std::string>> kWrites = {{"param-set", "CRUISE_SPEED", "2"}, {"mode", "GUIDED"}, {"arm"}, {"disarm"}, {"estop"}};
const char* const kSessionWrites[] = {
    "{\"id\":1,\"cmd\":\"param-set\",\"name\":\"CRUISE_SPEED\",\"value\":2,\"timeout\":0.5}\n",
    "{\"id\":1,\"cmd\":\"mode\",\"mode\":\"GUIDED\",\"timeout\":0.5}\n", "{\"id\":1,\"cmd\":\"arm\",\"timeout\":0.5}\n",
    "{\"id\":1,\"cmd\":\"disarm\",\"timeout\":0.5}\n", "{\"id\":1,\"cmd\":\"estop\",\"timeout\":0.5}\n",
    "{\"id\":1,\"cmd\":\"interval\",\"msg\":\"ATTITUDE\",\"hz\":4,\"timeout\":0.5}\n"};
// an override in every form the session knows, with enough time to stream
const char* const kSessionRc =
    "{\"id\":1,\"cmd\":\"rc\",\"ch\":{\"1\":1500,\"3\":1900},\"rate\":50}\n"
    "{\"id\":2,\"cmd\":\"estop\",\"timeout\":1}\n"
    "{\"id\":3,\"cmd\":\"rc\",\"ch\":{\"3\":1500},\"release\":true}\n";
const char* const kSessionForce = "{\"id\":1,\"cmd\":\"arm\",\"force\":true,\"timeout\":0.5}\n";

std::vector<std::string> with(std::vector<std::string> v, std::vector<std::string> more) { v.insert(v.end(), more.begin(), more.end()); return v; }

}  // namespace

TEST(the_image_build_reads) {
    const Result hb = run(g_mavcli, {"wait-heartbeat"}); CHECK_EQ(hb.rc, 0);
    const Result p = run(g_mavcli, {"param-get", "CRUISE_SPEED"});
    CHECK_EQ(p.rc, 0); CHECK(has(p, "\"value\": 1.5")); CHECK(p.got(mav::ParamRequestRead::ID) >= 1); CHECK_EQ(p.others(), 0);
    CHECK_EQ(p.sysid, 254);                                            // no ground station: nothing misses it when it ends
    const Result m = run(g_mavcli, {"monitor", "--for", "1"}); CHECK_EQ(m.rc, 0); CHECK(has(m, "HEARTBEAT")); CHECK_EQ(m.others(), 0);
    const Result s = run(g_mavcli, {"session"}, "{\"id\":1,\"cmd\":\"param-get\",\"name\":\"CRUISE_SPEED\"}\n{\"id\":2,\"cmd\":\"status\"}\n");
    CHECK(has(s, "\"value\":1.5")); CHECK(has(s, "\"mode\":\"HOLD\"")); CHECK_EQ(s.others(), 0);
}

TEST(the_image_build_sends_nothing_else) {
    for (const auto& w : kWrites) {
        const Result r = run(g_mavcli, w);
        CHECK_EQ(r.rc, 2); CHECK(has(r, "not in this build")); CHECK(r.n.empty());
    }
    for (const auto& w : std::vector<std::vector<std::string>>{{"rc-override", "3=1900", "--for", "1"}, {"arm", "--force"}, {"monitor", "--for", "1", "--request", "5"}}) {
        const Result r = run(g_mavcli, w); CHECK_EQ(r.rc, 2); CHECK(has(r, "not in this build")); CHECK(r.n.empty());
    }
    CHECK_EQ(run(g_mavcli, {"wait-heartbeat", "--sysid", "255"}).rc, 2);
    std::string all; for (const char* w : kSessionWrites) all += w;
    const Result s = run(g_mavcli, {"session"}, all + kSessionRc + kSessionForce);
    CHECK(has(s, "\"session\":true")); CHECK(has(s, "not in this build")); CHECK(!has(s, "\"ok\":true"));
    CHECK(s.got(mav::Heartbeat::ID) >= 1); CHECK_EQ(s.others(), 0);
}

TEST(the_service_build_commands_but_forces_and_overrides_nothing) {
    for (const auto& w : kWrites) { const Result r = run(g_service, with(w, {"--timeout", "1.2"})); CHECK(r.others() >= 1); CHECK_EQ(r.got(mav::RcChannelsOverride::ID), 0); }
    for (const char* w : kSessionWrites) { const Result r = run(g_service, {"session"}, w); CHECK(r.others() >= 1); }
    CHECK(run(g_service, {"monitor", "--for", "0.3", "--request", "5", "--msgs", "ATTITUDE", "--timeout", "1"}).commands >= 1);
    // the one forced command is an e-stop's disarm; it is sent although the heartbeat says HOLD and disarmed already
    CHECK(run(g_service, {"estop", "--timeout", "1.2"}).forced >= 1);
    CHECK(run(g_service, {"session"}, kSessionWrites[4]).forced >= 1);
    for (const auto& w : std::vector<std::vector<std::string>>{{"rc-override", "3=1900", "--for", "1"}, {"arm", "--force"}, {"disarm", "--force"}}) {
        const Result r = run(g_service, w); CHECK_EQ(r.rc, 2); CHECK(has(r, "needs mavcli_bench")); CHECK(r.n.empty());
    }
    const Result s = run(g_service, {"session"}, std::string(kSessionRc) + "{\"id\":4,\"cmd\":\"status\"}\n");
    CHECK(has(s, "needs mavcli_bench")); CHECK(!has(s, "\"streaming\"")); CHECK_EQ(s.got(mav::RcChannelsOverride::ID), 0);
    CHECK_EQ(run(g_service, {"session"}, kSessionForce).forced, 0);
}

TEST(the_bench_build_does_all) {
    const Result r = run(g_bench, {"rc-override", "3=1900", "--for", "1"});
    CHECK_EQ(r.rc, 0); CHECK(r.got(mav::RcChannelsOverride::ID) >= 15);
    const Result s = run(g_bench, {"session"}, kSessionRc);
    CHECK(has(s, "\"streaming\":true")); CHECK(s.got(mav::RcChannelsOverride::ID) >= 3);
    CHECK(run(g_bench, {"arm", "--force", "--timeout", "1.2"}).forced >= 1);
    CHECK(run(g_bench, {"session"}, kSessionForce).forced >= 1);
}

int main(int argc, char** argv) {
    if (argc != 4) { std::fprintf(stderr, "usage: builds_test <mavcli> <mavcli_service> <mavcli_bench>\n"); return 2; }
    g_mavcli = argv[1]; g_service = argv[2]; g_bench = argv[3];
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    for (auto& c : check::cases()) {
        const int before = check::failures(); c.fn();
        std::printf("%s %s\n", check::failures() == before ? "ok  " : "FAIL", c.name);
    }
    std::printf("%zu tests, %d failures\n", check::cases().size(), check::failures());
    return check::failures() ? 1 : 0;
}
