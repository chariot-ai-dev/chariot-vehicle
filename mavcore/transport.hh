// transport.hh: the byte channel to the autopilot. One reader thread and one writer thread may use it
// at the same time (the nodes MavLink and MavCtrl): write() and close() exclude each other. Endpoints:
//   serial:/dev/ttyRPMSG0[:baud]   a tty in raw mode (the board: RPMsg; the baud rate only if given)
// RPMsg ttys (the AI-64's R5F link) are datagram channels under a tty face: a read() returns one rpmsg
// message (<= 496 B: several frames, or part of one), a write() of more than 496 B fails, the speed is
// meaningless and termios may be refused. So: ONE frame per write() (frames are <= 280 B), a frame the
// kernel refuses is dropped (never the link), termios is best effort and restored on close, and a 0-byte
// read is "nothing yet"; it is the end only if poll() reports a hangup, too.
//   tcp:host:port                  a TCP client (ArduPilot SITL's serial ports)
//   udp:port                       listen on a UDP port; the first sender is the peer until reopened
//   udpout:host:port               send to a UDP peer
// Sending never blocks, and nothing waits here for its turn: put() hands ONE frame to the kernel, or its beginning,
// and resume() the rest of that one. Which frame, and whether it is still right, is its caller's decision at that
// moment (terminator.hh). Closing drops the rest; every open() is a new connection with a new number, and put() writes
// only to the connection its caller means. What the kernel (or an RPMsg ring) has taken is out of reach.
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

#include "mavcore/channel.hh"

namespace mavcore {

class Transport {
public:
    Transport() = default;
    ~Transport() { close(); }
    Transport(const Transport&) = delete;
    Transport& operator=(const Transport&) = delete;

    // open(), read() and close() belong to the reader thread, and only they give a descriptor back to the kernel. A
    // writer that finds the device gone ends the connection and leaves the descriptor to the reader: closed under a
    // read() that is just beginning, its number could be another file's by then.
    // `serial:` with a baud rate is a real port: if it does not take the settings, it does not open.
    bool open(const std::string& endpoint, std::string* err = nullptr);
    void close();
    void cancel() { cancel_ = true; }                // any thread: a TCP connect that is waiting ends, and later ones
    bool is_open() const { return fd_.load() >= 0; }
    int  fd() const { return fd_.load(); }
    // Bytes read (> 0), 0 on timeout, -1 on error or end of stream (the transport is closed).
    int  read(uint8_t* buf, size_t n, int timeout_ms);
    uint64_t connection() const { return conn_.load(); }      // the open connection's number (> 0), 0: closed
    // On connection `conn` only, and one system call at most.
    Put put(uint64_t conn, const uint8_t* buf, size_t n);
    Put resume(uint64_t conn);                       // DONE: nothing is half out
    void spoil(uint64_t conn);                       // its last byte, half of the checksum, is made wrong
    bool full() const { return full_.load(); }       // the last write found no room
    // For tools without a terminator: frames in order, the ones without room wait. Not together with put().
    bool write(const uint8_t* buf, size_t n);
    void flush();                                    // send what waits (write() does it, too)
    size_t queued();
    uint64_t drops() const { return drops_.load(); }
    uint64_t refused() const { return refused_.load(); }   // frames the kernel refused (EMSGSIZE, EINVAL ...)
    size_t max_write() const { return max_write_.load(); } // the largest single write() issued
    static constexpr size_t kTxQueueLimit = 2048;    // bytes that wait in write() at most

    // I/O trace: called with "rd" / "wr", the buffer, the call's return value and errno.
    using TraceFn = std::function<void(const char*, const uint8_t*, long, int)>;
    void set_trace(TraceFn f) { trace_ = std::move(f); }
    // Test seam: replace the read() / write() system calls on the descriptor.
    using IoFn = std::function<long(int, void*, size_t)>;
    void set_io_for_test(IoFn rd, IoFn wr) { rd_ = std::move(rd); wr_ = std::move(wr); }

private:
    bool opened(int fd);
    void close_locked();
    void broken();                                   // the writer: no connection any more, the descriptor waits in dead_
    Put put_locked(const uint8_t* buf, size_t n);
    Put resume_locked();
    void flush_locked();
    long sys_read(int fd, uint8_t* b, size_t n);
    long sys_write(int fd, const uint8_t* b, size_t n);
    std::vector<uint8_t> cur_; size_t off_ = 0;      // off_ > 0: cur_ has begun to leave
    std::deque<std::vector<uint8_t>> q_; size_t q_bytes_ = 0;     // write()'s
    std::atomic<bool> full_{false};
    std::atomic<uint64_t> conn_{0}; uint64_t opens_ = 0;
    bool have_tio_ = false; termios tio_saved_{};
    std::atomic<uint64_t> refused_{0};
    std::atomic<size_t> max_write_{0};
    TraceFn trace_;
    IoFn rd_, wr_;
    std::mutex wmu_;                 // everything that writes, and close()
    std::atomic<int> fd_{-1};
    int dead_ = -1;                  // under wmu_
    std::atomic<bool> cancel_{false};
    bool udp_ = false, have_peer_ = false, serial_ = false, lock_peer_ = false;
    std::atomic<uint64_t> drops_{0};
    sockaddr_in peer_{};
};

}  // namespace mavcore
