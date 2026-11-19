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
        if (tcgetattr(fd, &t) == 0) {             // not every RPMsg tty implements termios: best effort
            cfmakeraw(&t);
            t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~CRTSCTS;
            t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
            if (baud) {
                const speed_t s = baud_const(baud);
                if (!s) { ::close(fd); if (err) *err = "unsupported baud rate"; return false; }
                cfsetispeed(&t, s); cfsetospeed(&t, s);
            }
            if (tcsetattr(fd, TCSANOW, &t) != 0) { fail(err, "tcsetattr " + path); ::close(fd); return false; }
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
    txq_.clear();
    const int fd = fd_.exchange(-1);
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
        k = ::read(fd, buf, n);
    }
    if (k > 0) return static_cast<int>(k);
    if (k < 0 && (errno == EAGAIN || errno == EINTR)) return 0;
    if (k == 0 && (udp_ || serial_)) return 0;      // a raw tty returns 0 with no data: not an end
    close();                                         // end of stream or a hard error
    return -1;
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
    // A frame is queued whole or not at all; what the kernel does not take now stays at the head of the
    // queue and goes out first next time, so the wire never carries a cut frame. A full queue drops the
    // NEW frame (the next setpoint follows in 50 ms). Never waits.
    bool queued = true;
    if (txq_.size() + n > kTxQueueLimit) { ++drops_; queued = false; }
    else txq_.insert(txq_.end(), buf, buf + n);
    flush_locked();
    return queued && fd_.load() >= 0;
}

void Transport::flush() {
    std::lock_guard<std::mutex> l(wmu_);
    flush_locked();
}

void Transport::flush_locked() {
    const int fd = fd_.load();
    if (fd < 0 || udp_) { txq_.clear(); return; }
    size_t off = 0;
    while (off < txq_.size()) {
        const ssize_t k = serial_ ? ::write(fd, txq_.data() + off, txq_.size() - off)
                                  : ::send(fd, txq_.data() + off, txq_.size() - off, MSG_NOSIGNAL);
        if (k > 0) { off += static_cast<size_t>(k); continue; }
        if (k < 0 && errno == EINTR) continue;
        if (k < 0 && errno == EAGAIN) break;
        close_locked();
        return;
    }
    txq_.erase(txq_.begin(), txq_.begin() + static_cast<std::ptrdiff_t>(off));
}

size_t Transport::queued() {
    std::lock_guard<std::mutex> l(wmu_);
    return txq_.size();
}

}  // namespace mavcore
