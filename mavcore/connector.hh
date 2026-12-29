// connector.hh: the byte channel and the terminator put together, with one reader thread and one control
// thread. What the reader reads carries the time it was read and the connection it came from; the control
// thread hands it to the terminator, or drops it if that connection is gone. No Theia.
#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

#include "mavcore/outbox.hh"
#include "mavcore/terminator.hh"
#include "mavcore/transport.hh"

namespace mavcore {

class Connector : private Outbox {
public:
    Transport transport;                         // open(), read(): the reader thread

    Outbox& out() { return *this; }              // for the terminator's constructor

    // Reader thread: n bytes read at `ms` on connection `conn` (Transport::connection() after open()).
    void received(uint64_t conn, uint64_t ms, const uint8_t* d, size_t n);

    // Control thread, on every wake-up and before every request: a lost or replaced connection first, then
    // the received bytes in order, each with its own time, then (tick) the timers and the unsent frames.
    void service(Terminator& t, uint64_t now_ms, bool tick);

    // Control thread, at the end of the process: driving stops (HOLD, zero), and the frames that wait get
    // `limit_ms` to leave. The terminator is not to be used after it.
    void shutdown(Terminator& t, uint64_t (*clock)(), uint32_t limit_ms);

    uint64_t rx_overflow() const { return overflow_.load(); }     // bytes dropped: nobody called service()

private:
    bool send(Out kind, uint64_t key, const uint8_t* d, size_t n, uint64_t now_ms, uint64_t expires_ms) override;
    bool pending(uint64_t key) override { return transport.pending(key); }
    void cancel(uint64_t key) override { transport.cancel(key); }
    void cancel_motion() override { transport.cancel_motion(); }
    void cancel_all() override { transport.cancel_all(); }

    struct Chunk { uint64_t conn, ms; std::vector<uint8_t> d; };
    static constexpr size_t kRxLimit = 1 << 20;  // service() drains every 10 ms: 1 MiB is minutes of telemetry
    std::mutex mu_;                              // rx_, rx_bytes_
    std::vector<Chunk> rx_; size_t rx_bytes_ = 0;
    std::atomic<uint64_t> overflow_{0};
    uint64_t conn_ = 0;                          // the connection the terminator talks on, 0: none
};

}  // namespace mavcore
