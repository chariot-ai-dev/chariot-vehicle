// transport_test: the endpoints on loopback and a pseudo-terminal (the tty path of /dev/ttyRPMSG0).
#include <arpa/inet.h>
#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <sys/socket.h>
#include <unistd.h>

#include <poll.h>

#include <atomic>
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

// The last frame before the end is a HOLD. Unread bytes of the peer must not make the close a reset, and the end must come clearly
// after the frame: ArduPilot's simulator drops what it has not handled when it sees the end.
TEST(tcp_close_gives_the_last_frame_time) {
    using clock = std::chrono::steady_clock;
    uint16_t port; int s = listen_tcp(&port);
    Transport t; CHECK(t.open("tcp:127.0.0.1:" + std::to_string(port)));
    int c = ::accept(s, nullptr, nullptr); CHECK(c >= 0);
    uint8_t junk[3000] = {}; CHECK_EQ(::send(c, junk, sizeof junk, 0), ssize_t(sizeof junk));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const uint8_t hold[4] = {1, 2, 3, 4};
    ssize_t got = -1, end = -1; clock::duration between{};
    std::thread peer([&] {
        uint8_t b[16]; got = ::recv(c, b, sizeof b, 0); const auto at = clock::now();
        end = ::recv(c, b, sizeof b, 0); between = clock::now() - at;
        ::close(c);
    });
    CHECK(t.write(hold, 4));
    const auto t0 = clock::now(); t.close(); const auto took = clock::now() - t0;
    peer.join();
    CHECK_EQ(got, ssize_t(4)); CHECK_EQ(end, ssize_t(0));
    CHECK(between > std::chrono::milliseconds(40)); CHECK(took < std::chrono::milliseconds(250));
    ::close(s);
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

// ---- put, resume, spoil: one frame at a time ------------------------------------------------------------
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
    Put put(uint8_t fill, size_t n = 20) { const std::vector<uint8_t> f(n, fill); return t.put(t.connection(), f.data(), n); }
};
}  // namespace

TEST(put_keeps_nothing_that_has_not_begun) {
    Pty p; p.busy = true;
    CHECK(p.put(1) == Put::FULL); CHECK(p.put(2) == Put::FULL); CHECK(p.t.full()); CHECK_EQ(p.t.queued(), size_t(0));
    p.busy = false;
    CHECK(p.t.resume(p.t.connection()) == Put::DONE); CHECK_EQ(p.wire.size(), size_t(0));
    CHECK(p.put(3) == Put::DONE); CHECK(!p.t.full()); CHECK_EQ(p.wire.size(), size_t(1)); CHECK_EQ(int(p.wire[0][0]), 3);
}

TEST(a_frame_that_has_begun_ends_first_and_can_be_spoilt) {
    Pty p; std::vector<uint8_t> got; size_t room = 7;
    p.t.set_io_for_test(nullptr, [&](int, void* b, size_t n) -> long {
        if (room == 0) { errno = EAGAIN; return -1; }
        const size_t k = std::min(n, room); room -= k; got.insert(got.end(), static_cast<uint8_t*>(b), static_cast<uint8_t*>(b) + k); return long(k); });
    const uint64_t c = p.t.connection();
    CHECK(p.put(1) == Put::BEGUN); CHECK(p.t.resume(c) == Put::FULL); CHECK(p.put(2) == Put::FULL);       // not into the first
    p.t.spoil(c); room = 100;
    CHECK(p.put(2) == Put::FULL); CHECK(p.t.resume(c) == Put::DONE); CHECK(p.put(2) == Put::DONE);
    CHECK_EQ(got.size(), size_t(40)); CHECK_EQ(int(got[18]), 1); CHECK(got[19] != 1 && got[19] != 0xFD && got[19] != 0xFE); CHECK_EQ(int(got[20]), 2);
    for (int v : {0x02, 0x03, 0xFD, 0xFE, 0x57, 0x56}) {               // the last byte is never a frame start
        got.clear(); room = 1; std::vector<uint8_t> f(5, uint8_t(v)); p.t.put(c, f.data(), 5); p.t.spoil(c); room = 9; p.t.resume(c);
        CHECK(got.size() == 5 && got[4] != v && got[4] != 0xFD && got[4] != 0xFE);
    }
}

TEST(put_writes_only_to_the_connection_it_means) {
    Pty p; const uint64_t old = p.t.connection(); uint8_t f[4] = {};
    CHECK(old > 0); p.t.close(); CHECK_EQ(p.t.connection(), uint64_t(0));
    CHECK(p.t.put(old, f, 4) == Put::GONE); CHECK(p.t.put(0, f, 4) == Put::GONE);
    CHECK(p.t.open(std::string("serial:") + p.name)); CHECK(p.t.connection() != old);
    CHECK(p.t.put(old, f, 4) == Put::GONE); CHECK(p.t.resume(old) == Put::GONE); CHECK(p.t.put(p.t.connection(), f, 4) == Put::DONE);
}

TEST(put_says_what_became_of_a_frame) {
    Pty p; int e = EMSGSIZE; p.t.set_io_for_test(nullptr, [&](int, void*, size_t) -> long { errno = e; return -1; });
    CHECK(p.put(1) == Put::REFUSED); CHECK_EQ(p.t.refused(), uint64_t(1)); CHECK(p.t.is_open());
    e = EIO; CHECK(p.put(1) == Put::GONE); CHECK(!p.t.is_open());
    Transport u; for (int k = 0; k < 20 && !u.is_open(); ++k) u.open("udp:" + std::to_string(free_udp_port()));
    CHECK(u.is_open()); uint8_t f[4] = {};
    CHECK(u.put(u.connection(), f, 4) == Put::REFUSED);                // nobody to send it to
}

TEST(an_interrupted_write_is_not_tried_again_by_itself) {
    Pty p; int calls = 0; std::vector<int> say; std::vector<size_t> sizes;       // > 0: bytes taken, < 0: errno
    auto wr = [&](int, void*, size_t n) -> long { sizes.push_back(n); const int k = say.at(size_t(calls++)); if (k < 0) { errno = -k; return -1; } return std::min<long>(k, long(n)); };
    p.t.set_io_for_test(nullptr, wr); const uint64_t c = p.t.connection();
    say = {-EINTR, 7, -EINTR, 100, 100};
    CHECK(p.put(1) == Put::AGAIN); CHECK_EQ(calls, 1); CHECK(p.t.resume(c) == Put::DONE); CHECK_EQ(calls, 1); CHECK_EQ(p.t.queued(), size_t(0));       // nothing of it is left
    CHECK(p.put(2) == Put::BEGUN); CHECK(p.t.resume(c) == Put::AGAIN); CHECK_EQ(calls, 3); CHECK_EQ(p.t.queued(), size_t(13));
    CHECK(p.t.resume(c) == Put::DONE); CHECK_EQ(sizes.back(), size_t(13)); CHECK(p.put(3) == Put::DONE);
    // the tools' queue loses nothing by it
    calls = 0; say = {-EINTR, 5, -EINTR, 100}; const std::vector<uint8_t> f(20, 9); CHECK(p.t.write(f.data(), 20)); CHECK_EQ(calls, 4); CHECK_EQ(p.t.queued(), size_t(0));
    // a datagram: the same, and a full socket is no refusal
    Transport u; CHECK(u.open("udpout:127.0.0.1:9")); u.set_io_for_test(nullptr, wr); const uint64_t d = u.connection();
    calls = 0; say = {-EINTR, -EAGAIN, -ECONNREFUSED, 100};
    CHECK(u.put(d, f.data(), 20) == Put::AGAIN); CHECK_EQ(calls, 1); CHECK(u.put(d, f.data(), 20) == Put::FULL); CHECK(u.full()); CHECK_EQ(u.refused(), uint64_t(0));
    CHECK(u.put(d, f.data(), 20) == Put::REFUSED); CHECK_EQ(u.refused(), uint64_t(1)); CHECK(u.is_open()); CHECK(u.put(d, f.data(), 20) == Put::DONE); CHECK(!u.full());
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

// ---- the end of a device, and two threads ------------------------------------------------------------------

TEST(a_terminal_that_hung_up_is_closed_after_its_last_bytes) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name)); uint8_t b[64];
    CHECK_EQ(t.read(b, sizeof b, 5), 0); CHECK(t.is_open());               // quiet is not gone
    CHECK_EQ(long(::write(m, "last", 4)), 4L); ::close(m); ::close(sl);
    int n = 0, calls = 0; for (; t.is_open() && calls < 100; ++calls) { const int k = t.read(b, sizeof b, 5); if (k > 0) n += k; }
    CHECK(!t.is_open()); CHECK(calls < 10); CHECK(n == 4 || n == 0);       // the kernel may drop them, we do not
    CHECK(t.connection() == 0);
}

TEST(the_last_bytes_before_a_hangup_are_read) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name)); int left = 3;
    t.set_io_for_test([&](int, void*, size_t) -> long { return left > 0 ? left-- : 0; }, nullptr);
    ::close(m); ::close(sl); uint8_t b[64];
    CHECK_EQ(t.read(b, 64, 5), 3); CHECK_EQ(t.read(b, 64, 5), 2); CHECK_EQ(t.read(b, 64, 5), 1); CHECK_EQ(t.read(b, 64, 5), -1); CHECK(!t.is_open());
}

TEST(a_terminal_that_is_readable_without_data_is_no_busy_loop) {
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; CHECK(t.open(std::string("serial:") + name)); CHECK(::write(m, "x", 1) == 1);
    t.set_io_for_test([](int, void*, size_t) { return 0L; }, nullptr);     // the byte stays: poll() returns at once
    const auto t0 = std::chrono::steady_clock::now(); uint8_t b[8]; int n = 0;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(200)) { CHECK_EQ(t.read(b, 8, 20), 0); ++n; }
    CHECK(n <= 41); CHECK(t.is_open());
    ::close(m); ::close(sl);
}

TEST(a_serial_port_with_a_baud_rate_must_take_its_settings) {
    Transport t; std::string e;
    CHECK(!t.open("serial:/dev/null:115200", &e)); CHECK(e.find("settings") != std::string::npos); CHECK(!t.is_open());
    CHECK(t.open("serial:/dev/null", &e));                                 // an RPMsg terminal may refuse them
}

TEST(a_writer_that_finds_the_device_gone_leaves_the_descriptor_to_the_reader) {
    Pty p; const int fd = p.t.fd(); p.t.set_io_for_test(nullptr, [](int, void*, size_t) -> long { errno = EIO; return -1; });
    CHECK(p.put(1) == Put::GONE); CHECK(!p.t.is_open()); CHECK_EQ(p.t.connection(), uint64_t(0));
    CHECK(fcntl(fd, F_GETFD) != -1);                                       // the number is not free yet for another file
    uint8_t b[8]; CHECK_EQ(p.t.read(b, 8, 5), -1); CHECK_EQ(fcntl(fd, F_GETFD), -1);
    // open() and close() give it back, too
    CHECK(p.t.open(std::string("serial:") + p.name)); const int g = p.t.fd(); CHECK(p.put(1) == Put::GONE); p.t.close(); CHECK_EQ(fcntl(g, F_GETFD), -1);
}

TEST(reader_and_writer_share_a_dying_device) {                             // for the thread sanitizer
    int m, sl; char name[128]; CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0);
    Transport t; std::atomic<bool> stop{false}; std::atomic<int> n{0};
    t.set_io_for_test(nullptr, [&](int, void*, size_t k) -> long { if (++n % 7 == 0) { errno = EIO; return -1; } return long(k); });
    CHECK(t.open(std::string("serial:") + name));
    std::thread w([&] { const uint8_t f[20] = {}; while (!stop) t.put(t.connection(), f, 20); });
    uint8_t b[64]; for (int i = 0; i < 300; ++i) if (t.read(b, 64, 1) < 0) CHECK(t.open(std::string("serial:") + name));
    stop = true; w.join(); ::close(m); ::close(sl);
}

TEST(the_first_udp_peer_and_a_writer_at_once) {                            // for the thread sanitizer
    for (int i = 0; i < 20; ++i) {
        Transport t, peer; int port = 0;
        for (int k = 0; k < 20 && !t.is_open(); ++k) t.open("udp:" + std::to_string(port = free_udp_port()));      // another process may take it first
        CHECK(t.is_open()); CHECK(peer.open("udpout:127.0.0.1:" + std::to_string(port)));
        const uint8_t f[20] = {1}; std::atomic<bool> got{false};
        std::thread w([&] { for (int k = 0; k < 2000 && !got; ++k) { got = t.put(t.connection(), f, 20) == Put::DONE; std::this_thread::sleep_for(std::chrono::microseconds(100)); } });
        peer.write(f, 20); uint8_t b[64]; int r = 0; for (int k = 0; k < 100 && r <= 0; ++k) r = t.read(b, 64, 5);
        w.join(); CHECK_EQ(r, 20); CHECK(got);
    }
}

TEST(a_connect_that_waits_can_be_cancelled) {
    Transport t; std::string e;
    std::thread c([&] { std::this_thread::sleep_for(std::chrono::milliseconds(100)); t.cancel(); });
    const auto t0 = std::chrono::steady_clock::now(); CHECK(!t.open("tcp:192.0.2.1:5760", &e)); c.join();
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(600));
}

CHECK_MAIN()
