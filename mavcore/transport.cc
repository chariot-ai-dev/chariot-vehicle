#include "mavcore/transport.hh"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace mavcore {

namespace {
bool fail(std::string* err, const std::string& what) {
    if (err) *err = what + ": " + std::strerror(errno);
    return false;
}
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
    if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0 || !res) return false;
    std::memcpy(out, res->ai_addr, sizeof(*out));
    freeaddrinfo(res);
    return true;
}
}  // namespace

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
        fd_ = fd;
        return true;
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
                if (::poll(&pf, 1, 2000) != 1 || getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &sl) != 0 || soerr) {
                    errno = soerr ? soerr : ETIMEDOUT; fail(err, "connect " + rest); ::close(fd); return false;
                }
            }
            int one = 1; setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        } else { udp_ = true; peer_ = a; have_peer_ = true; lock_peer_ = true; }
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
        fd_ = fd;
        return true;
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
        fd_ = fd;
        return true;
    }
    if (err) *err = "unknown scheme: " + scheme;
    return false;
}

void Transport::close() {
    std::lock_guard<std::mutex> l(wmu_);
    close_locked();
}

void Transport::close_locked() {
    txq_.clear(); txq_bytes_ = 0; head_off_ = 0;
    const int fd = fd_.exchange(-1);
    if (fd >= 0 && have_tio_) tcsetattr(fd, TCSANOW, &tio_saved_);      // leave the port as we found it
    have_tio_ = false;
    if (fd >= 0) ::close(fd);
}

int Transport::read(uint8_t* buf, size_t n, int timeout_ms) {
    const int fd = fd_.load();
    if (fd < 0) return -1;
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
            if (!have_peer_) { peer_ = from; have_peer_ = true; lock_peer_ = true; }
        }
    } else {
        k = sys_read(fd, buf, n);
    }
    if (k > 0) return static_cast<int>(k);
    if (k < 0 && (errno == EAGAIN || errno == EINTR)) return 0;
    if (k == 0 && (udp_ || serial_)) return 0;      // a raw tty returns 0 with no data: not an end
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
    else k = serial_ ? long(::write(fd, b, n)) : long(::send(fd, b, n, MSG_NOSIGNAL));
    const int e = errno;
    if (trace_) trace_("wr", b, k, e);
    errno = e;
    return k;
}

bool Transport::write(const uint8_t* buf, size_t n) {
    std::lock_guard<std::mutex> l(wmu_);
    const int fd = fd_.load();
    if (fd < 0) return false;
    if (udp_) {
        if (!have_peer_) return false;
        return ::sendto(fd, buf, n, MSG_NOSIGNAL, reinterpret_cast<sockaddr*>(&peer_), sizeof(peer_)) ==
               static_cast<ssize_t>(n);
    }
    bool queued = true;
    if (txq_bytes_ + n > kTxQueueLimit) { ++drops_; queued = false; }
    else { txq_.emplace_back(buf, buf + n); txq_bytes_ += n; }
    flush_locked();
    return queued && fd_.load() >= 0;
}

void Transport::flush() {
    std::lock_guard<std::mutex> l(wmu_);
    flush_locked();
}

void Transport::flush_locked() {
    const int fd = fd_.load();
    if (fd < 0 || udp_) { txq_.clear(); txq_bytes_ = 0; head_off_ = 0; return; }
    while (!txq_.empty()) {
        std::vector<uint8_t>& f = txq_.front();
        const long k = sys_write(fd, f.data() + head_off_, f.size() - head_off_);   // one frame per write()
        if (k > 0) {
            head_off_ += size_t(k);
            if (head_off_ < f.size()) continue;            // a short write: the rest of THIS frame next
        } else if (k < 0 && errno == EINTR) {
            continue;
        } else if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS || errno == ENOMEM)) {
            return;                                        // no room now: the next flush (10 ms) tries again
        } else if (k < 0 && (errno == EMSGSIZE || errno == EINVAL || errno == E2BIG) && head_off_ == 0) {
            ++refused_;                                    // the channel refuses this frame: drop it, keep the link
        } else if (k == 0) {
            return;                                        // nothing taken: try later
        } else {
            close_locked();                                // EIO, ENXIO, EPIPE, EBADF ...: the device is gone
            return;
        }
        txq_bytes_ -= f.size(); head_off_ = 0;
        txq_.pop_front();
    }
}

size_t Transport::queued() {
    std::lock_guard<std::mutex> l(wmu_);
    return txq_bytes_;
}

}  // namespace mavcore
