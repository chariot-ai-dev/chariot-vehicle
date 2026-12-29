// connector.hh: the byte channel and the terminator put together, with one reader thread and one control
// thread. What the reader reads carries the time it was read and the connection it came from; the control
// thread hands it to the terminator, or drops it if that connection is gone. No Theia.
#pragma once
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

#include "mavcore/channel.hh"
#include "mavcore/terminator.hh"
#include "mavcore/transport.hh"

namespace mavcore {

uint64_t steady_ms();                            // the one clock of both threads

class Connector : private Channel {
public:
    explicit Connector(std::function<uint64_t()> clock = steady_ms) : clock_(std::move(clock)) {}
    Transport transport;                         // open(), read(): the reader thread

    Channel& channel() { return *this; }         // for the terminator's constructor

    // Reader thread: n bytes read at `ms` on connection `conn` (Transport::connection() after open()).
    void received(uint64_t conn, uint64_t ms, const uint8_t* d, size_t n);

    // Control thread, on every wake-up and before every request: a lost or replaced connection first, then
    // the received bytes in order, each with its own time, then (tick) the timers and what is to be sent. Whatever
    // arrives or changes meanwhile comes before the next frame that is not a stop.
    void service(Terminator& t, bool tick);

    // Control thread, at the end of the process: driving stops (HOLD, zero), and the stops that wait get
    // `limit_ms` to leave. The terminator is not to be used after it.
    void shutdown(Terminator& t, uint32_t limit_ms);

    uint64_t rx_overflow() const { return overflow_.load(); }     // bytes dropped: nobody called service()

private:
    uint64_t now() override { return clock_(); }
    bool current() override { return conn_ != 0 && transport.connection() == conn_; }
    bool unread() override { std::lock_guard<std::mutex> l(mu_); return !rx_.empty(); }
    Put  put(const uint8_t* d, size_t n) override { return transport.put(conn_, d, n); }
    Put  resume() override { return transport.resume(conn_); }
    void spoil() override { transport.spoil(conn_); }
    void reconcile(Terminator& t);

    struct Chunk { uint64_t conn, ms; std::vector<uint8_t> d; };
    static constexpr size_t kRxLimit = 1 << 20;  // service() drains every 10 ms: 1 MiB is minutes of telemetry
    std::function<uint64_t()> clock_;
    std::mutex mu_;                              // rx_, rx_bytes_
    std::vector<Chunk> rx_; size_t rx_bytes_ = 0;
    std::atomic<uint64_t> overflow_{0};
    uint64_t conn_ = 0;                          // the connection the terminator talks on, 0: none
};

}  // namespace mavcore
