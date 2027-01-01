#include "mavcore/transport.hh"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>

namespace mavcore {

namespace {
bool fail(std::string* err, const std::string& what) {
    if (err) *err = what + ": " + std::strerror(errno);
    return false;
}

bool no_room(int e) { return e == EAGAIN || e == EWOULDBLOCK || e == ENOBUFS || e == ENOMEM; }

speed_t baud_const(long b) {
    switch (b) {
        case 9600: return B9600; case 19200: return B19200; case 38400: return B38400;
        case 57600: return B57600; case 115200: return B115200; case 230400: return B230400;
        case 460800: return B460800; case 921600: return B921600; default: return 0;
    }
}
bool resolve(const std::string& host, const std::string& port, int socktype, sockaddr_in* out) {
    addrinfo hints{}, *res = nullptr;
    hints.ai_family = AF_INET; hints.ai_socktype = socktype;
    // An address first: it needs no name service. A name may take its time there, and nothing can interrupt that.
    hints.ai_flags = AI_NUMERICHOST;
    if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0) {
        hints.ai_flags = 0; res = nullptr;
        if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0 || !res) return false;
    }
    std::memcpy(out, res->ai_addr, sizeof(*out));
    freeaddrinfo(res);
    return true;
}
}  // namespace

bool Transport::opened(int fd) {
    std::lock_guard<std::mutex> l(wmu_);
    fd_ = fd; conn_ = ++opens_;
    return true;
}

bool Transport::open(const std::string& ep, std::string* err) {
    close();
    int fd = -1;
    const auto c = ep.find(':');
    if (c == std::string::npos) { if (err) *err = "endpoint without a scheme: " + ep; return false; }
    const std::string scheme = ep.substr(0, c), rest = ep.substr(c + 1);
    udp_ = false; have_peer_ = false; serial_ = false; lock_peer_ = false;
    if (scheme == "serial") {
        std::string path = rest; long baud = 0;
        const auto b = rest.rfind(':');
        if (b != std::string::npos) { path = rest.substr(0, b); baud = std::atol(rest.c_str() + b + 1); }
        serial_ = true;
        fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) return fail(err, "open " + path);
        termios t{};
        termios t0{};
        if (tcgetattr(fd, &t) == 0) {
            t0 = t;             // not every RPMsg tty implements termios: best effort
            cfmakeraw(&t);
            t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~CRTSCTS;
            t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
            if (baud) {
                const speed_t s = baud_const(baud);
                if (!s) { ::close(fd); if (err) *err = "unsupported baud rate"; return false; }
                cfsetispeed(&t, s); cfsetospeed(&t, s);
            }
            tio_saved_ = t0; have_tio_ = true;
            tcsetattr(fd, TCSANOW, &t);          // best effort: an rpmsg tty may refuse parts of it
            tcflush(fd, TCIOFLUSH);
        }
        termios is{};
        const speed_t want = baud ? baud_const(baud) : 0;
        if (baud && (tcgetattr(fd, &is) != 0 || cfgetispeed(&is) != want || cfgetospeed(&is) != want || (is.c_cflag & CSIZE) != CS8 ||
                     (is.c_lflag & (ICANON | ECHO)) || (is.c_iflag & (IXON | ICRNL)) || (is.c_oflag & OPOST))) {
            if (have_tio_) tcsetattr(fd, TCSANOW, &tio_saved_);
            have_tio_ = false; ::close(fd);
            if (err) *err = path + " does not take the serial settings";
            return false;
        }
        return opened(fd);
    }
    const auto p = rest.rfind(':');
    if (scheme == "tcp" || scheme == "udpout") {
        if (p == std::string::npos) { if (err) *err = "expected host:port in " + ep; return false; }
        sockaddr_in a{};
        const bool tcp = scheme == "tcp";
        if (!resolve(rest.substr(0, p), rest.substr(p + 1), tcp ? SOCK_STREAM : SOCK_DGRAM, &a)) {
            if (err) *err = "cannot resolve " + rest;
            return false;
        }
        fd = ::socket(AF_INET, (tcp ? SOCK_STREAM : SOCK_DGRAM) | SOCK_CLOEXEC, 0);
        if (fd < 0) return fail(err, "socket");
        if (tcp) {
            fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
            if (::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
                if (errno != EINPROGRESS) { fail(err, "connect " + rest); ::close(fd); return false; }
                pollfd pf{fd, POLLOUT, 0};
                int soerr = 0; socklen_t sl = sizeof(soerr);
                int r = 0;
                for (int i = 0; i < 40 && r == 0 && !cancel_; ++i) { r = ::poll(&pf, 1, 50); if (r < 0 && errno == EINTR) r = 0; }
                if (r != 1 || getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &sl) != 0 || soerr) {
                    errno = soerr ? soerr : ETIMEDOUT; fail(err, "connect " + rest); ::close(fd); return false;
                }
            }
            int one = 1; setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        } else { udp_ = true; peer_ = a; have_peer_ = true; lock_peer_ = true; }
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
        return opened(fd);
    }
    if (scheme == "udp") {
        char* end = nullptr;
        const long port = std::strtol(rest.c_str(), &end, 10);
        if (rest.empty() || *end || port <= 0 || port > 65535) { if (err) *err = "bad port: " + rest; return false; }
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port = htons(static_cast<uint16_t>(port));
        fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (fd < 0) return fail(err, "socket");
        int one = 1; setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        if (::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) { fail(err, "bind " + rest); ::close(fd); return false; }
        udp_ = true;
        return opened(fd);
    }
    if (err) *err = "unknown scheme: " + scheme;
    return false;
}

void Transport::close() {
    std::lock_guard<std::mutex> l(wmu_);
    close_locked();
}

void Transport::close_locked() {
    q_.clear(); q_bytes_ = 0; off_ = 0; conn_ = 0; full_ = false;
    int fd = fd_.exchange(-1);
    if (fd < 0) { fd = dead_; dead_ = -1; }
    else {
        // TCP, a simulator. What we wrote last is the HOLD, and both ways to lose it are closed here. ArduPilot's simulator throws
        // away what it has read but not yet handled when it sees our end, so that comes 60 ms later. And a socket that is closed with
        // unread bytes resets the connection, so we read until the peer has ended, too, or for 100 ms.
        int type = 0; socklen_t tl = sizeof type;
        if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &tl) == 0 && type == SOCK_STREAM) {
            auto read_on = [&](int ms) {                 // false: the peer has ended
                uint8_t rest[1024]; pollfd pf{fd, POLLIN, 0};
                const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
                while (std::chrono::steady_clock::now() < end) {
                    const int r = ::poll(&pf, 1, 10);
                    if (r < 0 && errno != EINTR) return false;
                    if (r > 0 && ::recv(fd, rest, sizeof rest, 0) <= 0) return false;
                }
                return true;
            };
            if (read_on(60) && ::shutdown(fd, SHUT_WR) == 0) read_on(100);
        }
    }
    if (fd >= 0 && have_tio_) tcsetattr(fd, TCSANOW, &tio_saved_);      // leave the port as we found it
    have_tio_ = false;
    if (fd >= 0) ::close(fd);
}

void Transport::broken() {
    cur_.clear(); q_.clear(); q_bytes_ = 0; off_ = 0; conn_ = 0; full_ = false;
    dead_ = fd_.exchange(-1);
}

int Transport::read(uint8_t* buf, size_t n, int timeout_ms) {
    const int fd = fd_.load();
    if (fd < 0) { close(); return -1; }              // the writer may have left it to us
    pollfd pf{fd, POLLIN, 0};
    const int r = ::poll(&pf, 1, timeout_ms);
    if (r == 0) return 0;
    if (r < 0) { if (errno == EINTR) return 0; close(); return -1; }
    ssize_t k;
    if (udp_) {
        sockaddr_in from{}; socklen_t fl = sizeof(from);
        k = ::recvfrom(fd, buf, n, 0, reinterpret_cast<sockaddr*>(&from), &fl);
        if (k > 0) {
            if (lock_peer_ && (from.sin_addr.s_addr != peer_.sin_addr.s_addr || from.sin_port != peer_.sin_port))
                return 0;                                // not our peer: ignored, never answered
            if (!lock_peer_) {
                std::lock_guard<std::mutex> l(wmu_);         // the writer reads it
                peer_ = from; have_peer_ = true; lock_peer_ = true;
            }
        }
    } else {
        k = sys_read(fd, buf, n);
    }
    if (k > 0) return static_cast<int>(k);
    if (k < 0 && (errno == EAGAIN || errno == EINTR)) return 0;
    if (k == 0 && udp_) return 0;
    if (k == 0 && serial_ && !(pf.revents & (POLLHUP | POLLERR | POLLNVAL))) {
        // a raw tty returns 0 with no data: not an end. But poll() may go on saying "readable"
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 5)));
        return 0;
    }
    close();                                         // end of stream or a hard error
    return -1;
}

long Transport::sys_read(int fd, uint8_t* b, size_t n) {
    const long k = rd_ ? rd_(fd, b, n) : long(::read(fd, b, n));
    const int e = errno;
    if (trace_) trace_("rd", b, k, e);
    errno = e;
    return k;
}

long Transport::sys_write(int fd, const uint8_t* b, size_t n) {
    size_t m = max_write_.load();
    while (n > m && !max_write_.compare_exchange_weak(m, n)) {}
    long k;
    if (wr_) k = wr_(fd, const_cast<uint8_t*>(b), n);
    else if (udp_) k = long(::sendto(fd, b, n, MSG_NOSIGNAL, reinterpret_cast<sockaddr*>(&peer_), sizeof(peer_)));
    else k = serial_ ? long(::write(fd, b, n)) : long(::send(fd, b, n, MSG_NOSIGNAL));
    const int e = errno;
    if (trace_) trace_("wr", b, k, e);
    errno = e;
    return k;
}

Put Transport::put(uint64_t conn, const uint8_t* buf, size_t n) {
    std::lock_guard<std::mutex> l(wmu_);
    return conn != 0 && conn == conn_ ? put_locked(buf, n) : Put::GONE;
}

Put Transport::resume(uint64_t conn) {
    std::lock_guard<std::mutex> l(wmu_);
    return conn != 0 && conn == conn_ ? resume_locked() : Put::GONE;
}

void Transport::spoil(uint64_t conn) {
    std::lock_guard<std::mutex> l(wmu_);
    if (conn == 0 || conn != conn_ || off_ == 0) return;
    uint8_t& b = cur_.back();
    b ^= 0xFF; if (b == 0xFD || b == 0xFE) b ^= 0x55;      // never a frame start
}

Put Transport::put_locked(const uint8_t* buf, size_t n) {
    if (fd_.load() < 0) return Put::GONE;
    if (off_ > 0) return Put::FULL;                        // the one before must end first
    if (udp_) {                                            // a datagram leaves whole or not at all, and no error ends the link
        if (!have_peer_) return Put::REFUSED;
        full_ = false;
        const long k = sys_write(fd_.load(), buf, n);
        if (k == long(n)) return Put::DONE;
        if (k < 0 && errno == EINTR) return Put::AGAIN;
        if (k < 0 && no_room(errno)) { full_ = true; return Put::FULL; }
        ++refused_;
        return Put::REFUSED;
    }
    cur_.assign(buf, buf + n);
    return resume_locked();
}

// One write(), and what it says about cur_ from off_ on. One frame per write().
Put Transport::resume_locked() {
    const int fd = fd_.load();
    if (fd < 0) return Put::GONE;
    if (cur_.empty()) return Put::DONE;
    full_ = false;
    const long k = sys_write(fd, cur_.data() + off_, cur_.size() - off_);
    if (k > 0) {
        off_ += size_t(k);
        if (off_ < cur_.size()) return Put::BEGUN;         // a short write: the rest of THIS frame next
        cur_.clear(); off_ = 0;
        return Put::DONE;
    }
    if (k < 0 && errno == EINTR) {                         // time has passed: whoever decided decides again
        if (off_ == 0) cur_.clear();
        return Put::AGAIN;
    }
    if (k == 0 || no_room(errno)) {
        if (off_ == 0) cur_.clear();
        full_ = true;
        return Put::FULL;
    }
    if ((errno == EMSGSIZE || errno == EINVAL || errno == E2BIG) && off_ == 0) {
        cur_.clear(); ++refused_;                          // the channel does not take this frame: the link stays
        return Put::REFUSED;
    }
    broken();                                              // EIO, ENXIO, EPIPE, EBADF ...: the device is gone
    return Put::GONE;
}

bool Transport::write(const uint8_t* buf, size_t n) {
    std::lock_guard<std::mutex> l(wmu_);
    if (fd_.load() < 0 || (udp_ && !have_peer_)) return false;
    if (q_bytes_ + n > kTxQueueLimit) { ++drops_; flush_locked(); return false; }
    q_.emplace_back(buf, buf + n); q_bytes_ += n;
    flush_locked();
    return fd_.load() >= 0;
}

void Transport::flush() {
    std::lock_guard<std::mutex> l(wmu_);
    flush_locked();
}

void Transport::flush_locked() {
    for (;;) {
        Put p;
        if (off_ > 0) p = resume_locked();
        else if (q_.empty()) return;
        else {
            const std::vector<uint8_t> f = q_.front();
            p = put_locked(f.data(), f.size());
            if (p == Put::GONE || p == Put::FULL) return;
            if (p == Put::AGAIN) continue;
            q_.pop_front(); q_bytes_ -= f.size();
            continue;
        }
        if (p == Put::FULL || p == Put::GONE) return;
    }
}

size_t Transport::queued() {
    std::lock_guard<std::mutex> l(wmu_);
    return (off_ > 0 ? cur_.size() - off_ : 0) + q_bytes_;
}

}  // namespace mavcore
