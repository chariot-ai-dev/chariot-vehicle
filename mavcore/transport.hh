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
    // Queues ONE frame (false: dropped whole because the queue is full, or closed) and sends what the
    // kernel takes, one frame per write(). Never blocks; never cuts a frame on the wire; no SIGPIPE.
    bool write(const uint8_t* buf, size_t n);
    void flush();                                    // send what is queued (write() does it too)
    size_t queued();
    uint64_t drops() const { return drops_.load(); }
    uint64_t refused() const { return refused_.load(); }   // frames the kernel refused (EMSGSIZE, EINVAL ...)
    size_t max_write() const { return max_write_.load(); } // the largest single write() issued
    static constexpr size_t kTxQueueLimit = 2048;    // bytes queued at most (~40 ms of our traffic)

    // I/O trace: called with "rd" / "wr", the buffer, the call's return value and errno.
    using TraceFn = std::function<void(const char*, const uint8_t*, long, int)>;
    void set_trace(TraceFn f) { trace_ = std::move(f); }
    // Test seam: replace the read() / write() system calls on the descriptor.
    using IoFn = std::function<long(int, void*, size_t)>;
    void set_io_for_test(IoFn rd, IoFn wr) { rd_ = std::move(rd); wr_ = std::move(wr); }

private:
    void close_locked();
    void flush_locked();
    long sys_read(int fd, uint8_t* b, size_t n);
    long sys_write(int fd, const uint8_t* b, size_t n);
    std::deque<std::vector<uint8_t>> txq_;   // whole frames; the head may be partly sent
    size_t txq_bytes_ = 0, head_off_ = 0;
    bool have_tio_ = false; termios tio_saved_{};
    std::atomic<uint64_t> refused_{0};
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
