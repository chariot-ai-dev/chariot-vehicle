#include "mavcore/connector.hh"

#include <algorithm>

namespace mavcore {

void Connector::received(uint64_t conn, uint64_t ms, const uint8_t* d, size_t n) {
    std::lock_guard<std::mutex> l(mu_);
    if (rx_bytes_ + n > kRxLimit) { overflow_.fetch_add(n); return; }
    rx_.push_back({conn, ms, std::vector<uint8_t>(d, d + n)});
    rx_bytes_ += n;
}

void Connector::service(Terminator& t, uint64_t now, bool tick) {
    std::vector<Chunk> rx;
    { std::lock_guard<std::mutex> l(mu_); rx.swap(rx_); rx_bytes_ = 0; }
    const uint64_t conn = transport.connection();        // 0: closed. Any open() gives a new number
    if (conn != conn_) {
        conn_ = 0;                                       // what the terminator still says belongs to no connection
        t.disconnected(now);
        conn_ = conn;
    }
    for (const Chunk& c : rx)
        if (c.conn == conn_) t.on_bytes(c.d.data(), c.d.size(), std::min(c.ms, now));
    if (!tick) return;
    t.tick(now);
    transport.flush(now);                                // what the kernel did not take last time
}

bool Connector::send(Out kind, uint64_t key, const uint8_t* d, size_t n, uint64_t now, uint64_t expires) {
    return conn_ != 0 && transport.send(conn_, kind, key, d, n, now, expires);
}

}  // namespace mavcore
