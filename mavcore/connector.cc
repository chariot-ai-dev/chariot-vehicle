#include "mavcore/connector.hh"

#include <algorithm>
#include <chrono>
#include <thread>

namespace mavcore {

uint64_t steady_ms() {
    using namespace std::chrono;
    return uint64_t(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

void Connector::received(uint64_t conn, uint64_t ms, const uint8_t* d, size_t n) {
    std::lock_guard<std::mutex> l(mu_);
    if (rx_bytes_ + n > kRxLimit) { overflow_.fetch_add(n); return; }
    rx_.push_back({conn, ms, std::vector<uint8_t>(d, d + n)});
    rx_bytes_ += n;
}

void Connector::reconcile(Terminator& t) {
    const uint64_t conn = transport.connection();        // 0: closed. Any open() gives a new number
    if (conn == conn_) return;
    conn_ = 0;                                           // what the terminator still says belongs to no connection
    t.disconnected(clock_());
    conn_ = conn;
}

void Connector::service(Terminator& t, bool tick) {
    bool ticked = false;
    for (int round = 0; round < 8; ++round) {            // bounded: what still comes waits for the next call
        reconcile(t);
        std::vector<Chunk> rx;
        { std::lock_guard<std::mutex> l(mu_); rx.swap(rx_); rx_bytes_ = 0; }
        for (const Chunk& c : rx) {
            reconcile(t);                                // the one before may have taken long
            if (c.conn == conn_) t.on_bytes(c.d.data(), c.d.size(), std::min(c.ms, clock_()));
        }
        reconcile(t);
        if (!unread()) {
            if (!tick || ticked) return;
            t.tick(clock_());
            ticked = true;
        }
        if (ticked && transport.connection() == conn_ && !unread()) return;
        ticked = false;                                  // it broke off before its last frame: once more
    }
}

void Connector::shutdown(Terminator& t, uint32_t limit_ms) {
    const uint64_t end = clock_() + limit_ms;
    service(t, false);
    t.disengage(clock_());                               // driving: HOLD and a zero now. Not driving: nothing
    while (t.stop_waits() && clock_() < end) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        service(t, false);
        t.poll(clock_());
    }
}

}  // namespace mavcore
