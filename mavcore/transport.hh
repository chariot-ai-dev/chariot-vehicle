// transport.hh: the byte channel to the autopilot. One reader thread and one writer thread may use it
// at the same time (the nodes MavLink and MavCtrl): write() and close() exclude each other. Endpoints:
//   serial:/dev/ttyRPMSG0[:baud]   a tty in raw mode (the board: RPMsg; the baud rate only if given)
//   tcp:host:port                  a TCP client (ArduPilot SITL's serial ports)
//   udp:port                       listen on a UDP port, answer the last sender
//   udpout:host:port               send to a UDP peer
#pragma once
#include <netinet/in.h>

#include <cstddef>
#include <cstdint>
#include <atomic>
#include <mutex>
#include <string>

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
    // The whole buffer or false (closed on a hard error; a full kernel buffer drops the frame, keeps the link).
    bool write(const uint8_t* buf, size_t n);

private:
    void close_locked();
    std::mutex wmu_;                 // write() and close()
    std::atomic<int> fd_{-1};
    bool udp_ = false, have_peer_ = false;
    sockaddr_in peer_{};
};

}  // namespace mavcore
