// transport_test: the endpoints on loopback and a pseudo-terminal (the tty path of /dev/ttyRPMSG0).
#include <arpa/inet.h>
#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <sys/socket.h>
#include <unistd.h>

#include <poll.h>

#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

#include "mavcore/transport.hh"
#include "test/check.hh"

using namespace mavcore;

static int listen_tcp(uint16_t* port) {
    int s = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
    bind(s, reinterpret_cast<sockaddr*>(&a), sizeof(a)); listen(s, 1);
    socklen_t l = sizeof(a); getsockname(s, reinterpret_cast<sockaddr*>(&a), &l);
    *port = ntohs(a.sin_port);
    return s;
}

TEST(bad_endpoints_are_refused_with_a_reason) {
    Transport t; std::string e;
    CHECK(!t.open("nonsense", &e)); CHECK(!e.empty());
    CHECK(!t.open("ftp:host:1", &e));
    CHECK(!t.open("serial:/dev/does-not-exist", &e)); CHECK(e.find("does-not-exist") != std::string::npos);
    CHECK(!t.open("tcp:127.0.0.1", &e));
    CHECK(!t.is_open());
    uint8_t b[4]; CHECK_EQ(t.read(b, 4, 1), -1); CHECK(!t.write(b, 4));
}

TEST(tcp_refused_connection) {
    uint16_t port; int s = listen_tcp(&port); ::close(s);
    Transport t; std::string e;
    CHECK(!t.open("tcp:127.0.0.1:" + std::to_string(port), &e)); CHECK(!t.is_open());
}

TEST(tcp_roundtrip_and_peer_close) {
    uint16_t port; int s = listen_tcp(&port);
    Transport t; CHECK(t.open("tcp:127.0.0.1:" + std::to_string(port)));
    int c = accept(s, nullptr, nullptr);
    const uint8_t out[5] = {1, 2, 3, 4, 5};
    CHECK(t.write(out, 5));
    uint8_t in[16]; CHECK_EQ(int(::read(c, in, 16)), 5); CHECK(std::memcmp(in, out, 5) == 0);
    CHECK_EQ(t.read(in, 16, 20), 0);                      // timeout
    CHECK_EQ(int(::write(c, "abc", 3)), 3);
    CHECK_EQ(t.read(in, 16, 500), 3); CHECK(std::memcmp(in, "abc", 3) == 0);
    ::close(c);
    CHECK_EQ(t.read(in, 16, 500), -1); CHECK(!t.is_open());   // end of stream closes the transport
    ::close(s);
}

static uint16_t free_udp_port() {
    int s = socket(AF_INET, SOCK_DGRAM, 0); sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bind(s, reinterpret_cast<sockaddr*>(&a), sizeof(a)); socklen_t l = sizeof(a); getsockname(s, reinterpret_cast<sockaddr*>(&a), &l);
    ::close(s); return ntohs(a.sin_port);
}

TEST(udp_listener_answers_its_first_peer_only) {
    const std::string port = std::to_string(free_udp_port());
    Transport srv; CHECK(srv.open("udp:" + port));
    Transport cli; CHECK(cli.open("udpout:127.0.0.1:" + port));
    Transport intruder; CHECK(intruder.open("udpout:127.0.0.1:" + port));
    uint8_t b[8];
    CHECK(!srv.write(b, 1));                               // no peer yet
    CHECK(cli.write(reinterpret_cast<const uint8_t*>("ping"), 4));
    CHECK_EQ(srv.read(b, 8, 500), 4);
    CHECK(srv.write(reinterpret_cast<const uint8_t*>("pong!"), 5));
    CHECK_EQ(cli.read(b, 8, 500), 5); CHECK(std::memcmp(b, "pong!", 5) == 0);
    CHECK(intruder.write(reinterpret_cast<const uint8_t*>("evil"), 4));
    CHECK_EQ(srv.read(b, 8, 200), 0);                      // ignored
    CHECK(srv.write(reinterpret_cast<const uint8_t*>("x"), 1));
    CHECK_EQ(cli.read(b, 8, 500), 1); CHECK_EQ(intruder.read(b, 8, 100), 0);
    Transport bad; std::string e; CHECK(!bad.open("udp:99999", &e)); CHECK(!bad.open("udp:12ab", &e));
}

TEST(tcp_write_after_peer_close_does_not_kill_the_process) {
    uint16_t port; int s = listen_tcp(&port);
    Transport t; CHECK(t.open("tcp:127.0.0.1:" + std::to_string(port)));
    int c = accept(s, nullptr, nullptr); ::close(c); ::close(s);
    uint8_t b[64] = {};
    bool any_false = false;
    for (int i = 0; i < 50; ++i) { any_false |= !t.write(b, sizeof b); usleep(1000); }
    CHECK(any_false); CHECK(!t.is_open());                 // reached: no SIGPIPE
}

TEST(connect_to_an_unroutable_host_is_bounded) {
    Transport t; std::string e;
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(!t.open("tcp:192.0.2.1:5760", &e));
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    CHECK(ms < 2600);
}

TEST(stalled_tty_reader_write_is_bounded_and_frames_are_whole) {
    int m, sl; char name[128];
    CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    uint8_t f[280]; for (int i = 0; i < 280; ++i) f[i] = uint8_t(i);
    int ok = 0; long worst = 0;
    for (int i = 0; i < 400; ++i) {                        // nobody reads the master side
        const auto t0 = std::chrono::steady_clock::now();
        ok += t.write(f, sizeof f);
        worst = std::max<long>(worst, std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count());
    }
    CHECK(worst < 20); CHECK(ok > 0); CHECK(t.drops() > 0); CHECK(t.is_open());
    std::vector<uint8_t> got(1 << 20); size_t n = 0;
    for (int idle = 0; idle < 3;) {                       // the reader wakes up: drain, flush, until both are empty
        pollfd pf{m, POLLIN, 0};
        if (poll(&pf, 1, 20) > 0) { int r = int(::read(m, got.data() + n, got.size() - n)); if (r > 0) { n += size_t(r); idle = 0; } }
        else { t.flush(); if (t.queued() == 0) ++idle; }
    }
    CHECK_EQ(n % sizeof f, size_t(0));                    // whole frames only
    CHECK_EQ(n / sizeof f, size_t(ok));
    ::close(m); ::close(sl);
}

TEST(serial_pty_is_raw_and_binary_clean) {
    int m, sl; char name[128];
    CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; std::string e;
    CHECK(t.open(std::string("serial:") + name + ":115200", &e));
    uint8_t all[256]; for (int i = 0; i < 256; ++i) all[i] = uint8_t(i);   // 0x03, 0x0A, 0x0D, 0x11, 0x13, 0xFD ...
    CHECK(t.write(all, 256));
    uint8_t in[512]; int got = 0;
    for (int k = 0; k < 50 && got < 256; ++k) { int r = int(::read(m, in + got, 512 - got)); if (r > 0) got += r; else usleep(2000); }
    CHECK_EQ(got, 256); CHECK(std::memcmp(in, all, 256) == 0);
    CHECK_EQ(int(::write(m, all, 256)), 256);
    got = 0;
    for (int k = 0; k < 50 && got < 256; ++k) { int r = t.read(in + got, 512 - got, 20); if (r > 0) got += r; }
    CHECK_EQ(got, 256); CHECK(std::memcmp(in, all, 256) == 0);   // no echo, no translation
    CHECK_EQ(t.read(in, 16, 10), 0);
    ::close(m); ::close(sl);
}

TEST(reopen_replaces_the_descriptor) {
    uint16_t port; int s = listen_tcp(&port);
    Transport t; CHECK(t.open("tcp:127.0.0.1:" + std::to_string(port)));
    int fd1 = t.fd(); CHECK(fd1 >= 0);
    CHECK(t.open("tcp:127.0.0.1:" + std::to_string(port))); CHECK(t.is_open()); CHECK(fd1 >= 0);
    t.close(); CHECK(!t.is_open()); t.close();
    ::close(s);
}

// ---- the RPMsg tty (the AI-64): one datagram per read / write, writes > 496 B refused ---------------
namespace {
struct RpmsgEmu {
    std::vector<std::vector<uint8_t>> wire;          // what the R5F received, one entry per write()
    int fail_errno = 0;                              // force an error on every write
    size_t refuse_len = 0;                           // refuse exactly this length (EMSGSIZE)
    int busy_from = -1, busy_to = -1, calls = 0;     // writes [from, to) find no room (EAGAIN): the R5F is slow
    long write(const void* b, size_t n) {
        const int c = calls++;
        if (c >= busy_from && c < busy_to) { errno = EAGAIN; return -1; }
        if (fail_errno) { errno = fail_errno; return -1; }
        if (n > 496 || n == refuse_len) { errno = EMSGSIZE; return -1; }
        const uint8_t* p = static_cast<const uint8_t*>(b);
        wire.emplace_back(p, p + n);
        return long(n);
    }
};
}  // namespace

TEST(rpmsg_one_frame_per_write_even_in_a_burst) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    RpmsgEmu emu; emu.busy_from = 2; emu.busy_to = 12;   // no room for a while: frames pile up in the queue
    t.set_io_for_test(nullptr, [&](int, void* b, size_t n) { return emu.write(b, n); });
    // the burst after link-up: 9 stream requests (COMMAND_LONG, 45 B) + a heartbeat + setpoints
    std::vector<std::vector<uint8_t>> frames;
    for (int i = 0; i < 9; ++i) frames.push_back(std::vector<uint8_t>(45, uint8_t(i)));
    frames.push_back(std::vector<uint8_t>(21, 0xAA));
    for (int i = 0; i < 6; ++i) frames.push_back(std::vector<uint8_t>(63, uint8_t(0x50 + i)));
    for (auto& f : frames) CHECK(t.write(f.data(), f.size()));
    for (int i = 0; i < 5; ++i) t.flush();               // the 10 ms ticks
    CHECK(t.is_open());
    CHECK_EQ(emu.wire.size(), frames.size());
    for (size_t i = 0; i < frames.size() && i < emu.wire.size(); ++i) CHECK(emu.wire[i] == frames[i]);
    CHECK(t.max_write() <= 280);
    ::close(m); ::close(sl);
}

TEST(rpmsg_a_refused_frame_is_dropped_the_link_stays) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    RpmsgEmu emu; emu.refuse_len = 33;
    t.set_io_for_test(nullptr, [&](int, void* b, size_t n) { return emu.write(b, n); });
    std::vector<uint8_t> a(20, 1), bad(33, 2), c(40, 3);
    t.write(a.data(), a.size()); t.write(bad.data(), bad.size()); t.write(c.data(), c.size());
    CHECK(t.is_open()); CHECK_EQ(t.refused(), uint64_t(1));
    CHECK_EQ(emu.wire.size(), size_t(2)); CHECK(emu.wire.back() == c); CHECK_EQ(t.queued(), size_t(0));
    ::close(m); ::close(sl);
}

TEST(rpmsg_short_write_finishes_the_same_frame_first) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    std::vector<uint8_t> got; int calls = 0;
    t.set_io_for_test(nullptr, [&](int, void* b, size_t n) {
        ++calls; const size_t k = std::min<size_t>(n, 10);            // the kernel takes 10 B at a time
        got.insert(got.end(), static_cast<uint8_t*>(b), static_cast<uint8_t*>(b) + k); return long(k); });
    std::vector<uint8_t> f1(25, 7), f2(12, 8);
    t.write(f1.data(), f1.size()); t.write(f2.data(), f2.size());
    std::vector<uint8_t> want = f1; want.insert(want.end(), f2.begin(), f2.end());
    CHECK(got == want); CHECK_EQ(calls, 5);                           // 10+10+5, then 10+2: never two frames in one call
    ::close(m); ::close(sl);
}

TEST(rpmsg_a_device_error_closes) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    RpmsgEmu emu; emu.fail_errno = EIO;
    t.set_io_for_test(nullptr, [&](int, void* b, size_t n) { return emu.write(b, n); });
    uint8_t f[10] = {}; CHECK(!t.write(f, 10)); CHECK(!t.is_open());
    ::close(m); ::close(sl);
}

TEST(rpmsg_a_zero_byte_read_is_not_an_end) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    t.set_io_for_test([&](int fd, void* b, size_t n) { (void)::read(fd, b, n); return 0L; }, nullptr);
    CHECK_EQ(int(::write(m, "x", 1)), 1);                              // readable, but read() says 0
    uint8_t buf[16];
    for (int i = 0; i < 5; ++i) CHECK_EQ(t.read(buf, sizeof buf, 50), 0);
    CHECK(t.is_open());
    ::close(m); ::close(sl);
}

// ---- the outbox: what waits, in which order it leaves, and what is taken back --------------------------
namespace {
struct Pty {
    int m, sl; char name[128]; std::vector<std::vector<uint8_t>> wire; bool busy = false; Transport t;
    Pty() {
        CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0); CHECK(t.open(std::string("serial:") + name));
        t.set_io_for_test(nullptr, [this](int, void* b, size_t n) -> long {
            if (busy) { errno = EAGAIN; return -1; }
            const uint8_t* p = static_cast<const uint8_t*>(b); wire.emplace_back(p, p + n); return long(n); });
    }
    ~Pty() { t.close(); ::close(m); ::close(sl); }
    bool put(Out k, uint64_t key, uint8_t fill, size_t n = 20, uint64_t exp = kNever) {
        const std::vector<uint8_t> f(n, fill); return t.send(t.connection(), k, key, f.data(), n, 0, exp);
    }
    std::vector<int> order() const { std::vector<int> o; for (auto& f : wire) o.push_back(f[0]); return o; }
};
}  // namespace

TEST(outbox_stop_control_motion_and_one_frame_per_key) {
    Pty p; p.busy = true;
    p.put(Out::MOTION, 2, 1); p.put(Out::CONTROL, 10, 2); p.put(Out::CONTROL, 11, 3); p.put(Out::STOP, 12, 4);
    p.put(Out::MOTION, 2, 5); p.put(Out::CONTROL, 10, 6); p.put(Out::STOP, 11, 7);       // each replaces its predecessor
    CHECK(p.t.pending(10)); CHECK(!p.t.pending(99)); p.put(Out::CONTROL, 13, 8); p.t.cancel(13);
    p.busy = false; p.t.flush();
    CHECK(p.order() == std::vector<int>({4, 7, 6, 5})); CHECK(!p.t.pending(10)); CHECK_EQ(p.t.queued(), size_t(0));
}

TEST(outbox_a_full_queue_makes_room_for_a_stop) {
    Pty p; p.busy = true;
    int taken = 0; for (uint64_t k = 100; k < 200; ++k) taken += p.put(Out::CONTROL, k, 1, 100);
    CHECK_EQ(taken, 20); CHECK(p.put(Out::STOP, 1, 9, 100)); CHECK(p.put(Out::STOP, 2, 8, 100));
    p.busy = false; p.t.flush(); auto o = p.order();
    CHECK(o.size() == 20 && o[0] == 9 && o[1] == 8);
}

TEST(outbox_expiry_and_connections) {
    Pty p; p.busy = true;
    p.put(Out::MOTION, 2, 1, 20, 100); p.put(Out::CONTROL, 3, 2, 20, 200); p.put(Out::CONTROL, 4, 3);
    p.busy = false; p.t.flush(200); CHECK(p.order() == std::vector<int>({3}));
    const uint64_t old = p.t.connection(); uint8_t f[4] = {};
    CHECK(old > 0); p.t.close(); CHECK_EQ(p.t.connection(), uint64_t(0));
    CHECK(!p.t.send(old, Out::STOP, 1, f, 4, 0, kNever)); CHECK(!p.t.send(0, Out::STOP, 1, f, 4, 0, kNever));
    CHECK(p.t.open(std::string("serial:") + p.name)); CHECK(p.t.connection() != old);
    CHECK(!p.t.send(old, Out::STOP, 1, f, 4, 0, kNever)); CHECK(p.t.send(p.t.connection(), Out::STOP, 1, f, 4, 0, kNever));
}

TEST(serial_termios_restored_on_close) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    termios t0{}; tcgetattr(sl, &t0); t0.c_cc[VMIN] = 1; t0.c_cc[VTIME] = 0; tcsetattr(sl, TCSANOW, &t0);
    {
        Transport t; CHECK(t.open(std::string("serial:") + name));
        termios in{}; tcgetattr(sl, &in); CHECK_EQ(int(in.c_cc[VMIN]), 0);       // ours while open
    }
    termios after{}; tcgetattr(sl, &after);
    CHECK_EQ(int(after.c_cc[VMIN]), 1); CHECK_EQ(int(after.c_lflag & ICANON), int(t0.c_lflag & ICANON));
    ::close(m); ::close(sl);
}

TEST(trace_sees_every_read_and_write) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name));
    int rd = 0, wr = 0;
    t.set_trace([&](const char* d, const uint8_t*, long k, int) { if (d[0] == 'r') rd += k > 0; else wr += k > 0; });
    uint8_t f[8] = {1, 2, 3, 4, 5, 6, 7, 8}; t.write(f, 8);
    CHECK_EQ(int(::write(m, f, 8)), 8); uint8_t b[16];
    for (int i = 0; i < 20 && rd == 0; ++i) t.read(b, sizeof b, 20);
    CHECK_EQ(wr, 1); CHECK(rd >= 1);
    ::close(m); ::close(sl);
}

CHECK_MAIN()
