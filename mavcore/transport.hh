// transport.hh: the byte channel to the autopilot. One reader thread and one writer thread may use it
// at the same time (the nodes MavLink and MavCtrl): write() and close() exclude each other. Endpoints:
//   serial:/dev/ttyRPMSG0[:baud]   a tty in raw mode (the board: RPMsg; the baud rate only if given)
// RPMsg ttys (the AI-64's R5F link) are datagram channels under a tty face: a read() returns one rpmsg
// message (<= 496 B: several frames, or part of one), a write() of more than 496 B fails, the speed is
// meaningless and termios may be refused. So: ONE frame per write() (frames are <= 280 B), a frame the
// kernel refuses is dropped (never the link), termios is best effort and restored on close, and a 0-byte
// read is "nothing yet", never an end.
//   tcp:host:port                  a TCP client (ArduPilot SITL's serial ports)
//   udp:port                       listen on a UDP port; the first sender is the peer until reopened
//   udpout:host:port               send to a UDP peer
// Sending never blocks. What the kernel does not take waits here, whole frames, in the order of Out (outbox.hh):
// stop, control, and one replaceable setpoint. Closing drops everything unsent; every open() is a new connection
// with a new number, and send() writes only to the connection its caller means. What the kernel (or an RPMsg
// ring) has taken is out of reach.
#pragma once
#include <netinet/in.h>

#include <cstddef>
#include <cstdint>
#include <termios.h>

#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "mavcore/outbox.hh"

namespace mavcore {

class Transport {
public:
    Transport() = default;
    ~Transport() { close(); }
    Transport(const Transport&) = delete;
    Transport& operator=(const Transport&) = delete;

    bool open(const std::string& endpoint, std::string* err = nullptr);
    void close();
    bool is_open() const { return fd_.load() >= 0; }
    int  fd() const { return fd_.load(); }
    // Bytes read (> 0), 0 on timeout, -1 on error or end of stream (the transport is closed).
    int  read(uint8_t* buf, size_t n, int timeout_ms);
    uint64_t connection() const { return conn_.load(); }      // the open connection's number (> 0), 0: closed
    // Outbox, on connection `conn` only.
    bool send(uint64_t conn, Out kind, uint64_t key, const uint8_t* buf, size_t n, uint64_t now_ms, uint64_t expires_ms);
    bool pending(uint64_t key);                      // or the channel closed before it had left
    void cancel(uint64_t key);
    void cancel_motion();
    void cancel_all();
    // A plain CONTROL frame on whatever is open, for tools that are not the terminator.
    bool write(const uint8_t* buf, size_t n);
    void flush(uint64_t now_ms = 0);                 // send what waits (send() and write() do it too)
    size_t queued();
    uint64_t drops() const { return drops_.load(); }
    uint64_t refused() const { return refused_.load(); }   // frames the kernel refused (EMSGSIZE, EINVAL ...)
    uint64_t withdrawn() const { return withdrawn_.load(); }   // unsent frames replaced, cancelled or expired
    size_t max_write() const { return max_write_.load(); } // the largest single write() issued
    static constexpr size_t kTxQueueLimit = 2048;    // bytes of STOP and CONTROL queued at most; a STOP evicts CONTROL

    // I/O trace: called with "rd" / "wr", the buffer, the call's return value and errno.
    using TraceFn = std::function<void(const char*, const uint8_t*, long, int)>;
    void set_trace(TraceFn f) { trace_ = std::move(f); }
    // Test seam: replace the read() / write() system calls on the descriptor.
    using IoFn = std::function<long(int, void*, size_t)>;
    void set_io_for_test(IoFn rd, IoFn wr) { rd_ = std::move(rd); wr_ = std::move(wr); }

private:
    struct Item { Out kind; uint64_t key; std::vector<uint8_t> f; uint64_t expires; uint64_t id = 0; };
    bool opened(int fd);
    void close_locked();
    bool send_locked(Out kind, uint64_t key, const uint8_t* buf, size_t n, uint64_t expires);
    void flush_locked();
    void erase_key(uint64_t key);
    void spoil();
    long sys_read(int fd, uint8_t* b, size_t n);
    long sys_write(int fd, const uint8_t* b, size_t n);
    std::deque<Item> q_[3];                  // unsent frames by Out; MOTION holds one at most
    std::vector<uint64_t> lost_;             // the keys of what had not left when the channel closed, until cancel_all()
    size_t q_bytes_ = 0;                     // of STOP and CONTROL
    Item cur_{}; size_t off_ = 0;            // off_ > 0: cur_ has begun to leave, and must end first
    uint64_t now_ = 0;                       // the latest time a caller gave
    std::atomic<uint64_t> conn_{0}; uint64_t opens_ = 0;
    std::atomic<uint64_t> withdrawn_{0};
    bool have_tio_ = false; termios tio_saved_{};
    std::atomic<uint64_t> refused_{0};
    uint64_t ids_ = 0, refused_id_ = 0;      // the last frame taken, the last one refused
    std::atomic<size_t> max_write_{0};
    TraceFn trace_;
    IoFn rd_, wr_;
    std::mutex wmu_;                 // write() and close()
    std::atomic<int> fd_{-1};
    bool udp_ = false, have_peer_ = false, serial_ = false, lock_peer_ = false;
    std::atomic<uint64_t> drops_{0};
    sockaddr_in peer_{};
};

}  // namespace mavcore
