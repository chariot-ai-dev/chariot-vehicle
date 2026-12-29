// rc_override_test: which build of mavcli can send RC_CHANNELS_OVERRIDE. Each binary talks to a scripted
// autopilot on a TCP port of this host. mavcli (the one that may go into an image) refuses `rc-override` and the
// session command `rc`, and no override leaves it; mavcli_bench sends them (so the check itself can fail).
//   rc_override_test <mavcli> <mavcli_bench>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <string>
#include <vector>

#include "mavproto/mav_frame.hh"
#include "test/check.hh"

namespace {

std::string g_mavcli, g_bench;

struct Result { int rc = -1; std::string out; int heartbeats = 0, overrides = 0; };

// runs `bin args... --endpoint tcp:127.0.0.1:<port>` against an autopilot that only sends heartbeats and counts
// what it receives; `input` goes to its stdin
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
                    r.heartbeats += f.msgid == mav::Heartbeat::ID; r.overrides += f.msgid == mav::RcChannelsOverride::ID; });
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

// an override in every form the session knows, then enough time to stream, then quit
const char* const kSession =
    "{\"id\":1,\"cmd\":\"rc\",\"ch\":{\"1\":1500,\"3\":1900},\"rate\":50}\n"
    "{\"id\":2,\"cmd\":\"param-get\",\"name\":\"NONE\",\"timeout\":1}\n"
    "{\"id\":3,\"cmd\":\"rc\",\"ch\":{\"3\":1500},\"release\":true}\n";

}  // namespace

TEST(mavcli_connects_but_refuses_rc_override) {
    const Result hb = run(g_mavcli, {"wait-heartbeat"});
    CHECK_EQ(hb.rc, 0); CHECK(hb.heartbeats >= 1);                     // the scripted autopilot is good enough
    const Result r = run(g_mavcli, {"rc-override", "3=1900", "--for", "1"});
    CHECK_EQ(r.rc, 2); CHECK(has(r, "no RC override in this build")); CHECK_EQ(r.overrides, 0);
}

TEST(mavcli_session_refuses_rc) {
    const Result r = run(g_mavcli, {"session"}, kSession + std::string("{\"id\":4,\"cmd\":\"status\"}\n"));
    CHECK(has(r, "\"session\":true")); CHECK(has(r, "no RC override in this build"));
    CHECK(!has(r, "\"streaming\"")); CHECK(r.heartbeats >= 1); CHECK_EQ(r.overrides, 0);
}

TEST(mavcli_bench_sends_them) {
    const Result r = run(g_bench, {"rc-override", "3=1900", "--for", "1"});
    CHECK_EQ(r.rc, 0); CHECK(r.overrides >= 15);
    const Result s = run(g_bench, {"session"}, kSession);
    CHECK(has(s, "\"streaming\":true")); CHECK(s.overrides >= 3);
}

int main(int argc, char** argv) {
    if (argc != 3) { std::fprintf(stderr, "usage: rc_override_test <mavcli> <mavcli_bench>\n"); return 2; }
    g_mavcli = argv[1]; g_bench = argv[2];
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    for (auto& c : check::cases()) {
        const int before = check::failures(); c.fn();
        std::printf("%s %s\n", check::failures() == before ? "ok  " : "FAIL", c.name);
    }
    std::printf("%zu tests, %d failures\n", check::cases().size(), check::failures());
    return check::failures() ? 1 : 0;
}
