// transport_test: the endpoints on loopback and a pseudo-terminal (the tty path of /dev/ttyRPMSG0).
#include <arpa/inet.h>
#include <fcntl.h>
#include <pty.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <thread>

#include "mavcore/transport.hh"
#include "test/check.hh"

using mavcore::Transport;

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

TEST(udp_listener_answers_the_last_sender) {
    Transport srv; CHECK(srv.open("udp:47611"));
    Transport cli; CHECK(cli.open("udpout:127.0.0.1:47611"));
    uint8_t b[8];
    CHECK(!srv.write(b, 1));                               // no peer yet
    CHECK(cli.write(reinterpret_cast<const uint8_t*>("ping"), 4));
    CHECK_EQ(srv.read(b, 8, 500), 4);
    CHECK(srv.write(reinterpret_cast<const uint8_t*>("pong!"), 5));
    CHECK_EQ(cli.read(b, 8, 500), 5); CHECK(std::memcmp(b, "pong!", 5) == 0);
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
    CHECK(t.open("tcp:127.0.0.1:" + std::to_string(port))); CHECK(t.is_open());
    t.close(); CHECK(!t.is_open()); t.close();
    ::close(s);
}

CHECK_MAIN()
