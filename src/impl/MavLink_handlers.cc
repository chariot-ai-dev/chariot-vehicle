// MavLink: the byte channel's thread. Opens MavCtrl's `endpoint`, reads, deposits the bytes for MavCtrl
// and wakes it; reopens the device 1 s after an error. It never writes and never speaks Theia.
#include "lib/MavLink.hh"

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "GenServer.hh"
#include "ParamsConfig.hh"
#include "impl/mav_hub.hh"
#include "lib/MavCtrl.hh"

namespace ara::mavlink {

namespace {
constexpr size_t kRxLimit = 1 << 20;      // MavCtrl drains every 10 ms: 1 MiB is minutes of telemetry
}

void MavLink::do_start() {}

void MavLink::do_loop() {
    auto& hub = MavHub::instance();
    const std::string endpoint =
        ::theia::runtime::get_config().node("mav_ctrl").str("endpoint", "serial:/dev/ttyRPMSG0");
    std::fprintf(stderr, "[%s] endpoint %s\n", kNodeName, endpoint.c_str());
    uint8_t buf[4096];
    bool was_open = false, said = false;
    while (!stop_requested()) {
        if (!hub.transport.is_open()) {
            if (was_open) { std::fprintf(stderr, "[%s] %s closed\n", kNodeName, endpoint.c_str()); was_open = false; }
            std::string err;
            if (!hub.transport.open(endpoint, &err)) {
                if (!said) { std::fprintf(stderr, "[%s] cannot open: %s (retrying every second)\n", kNodeName, err.c_str()); said = true; }
                for (int i = 0; i < 10 && !stop_requested(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            hub.reopens.fetch_add(1);
            was_open = true; said = false;
            std::fprintf(stderr, "[%s] %s open\n", kNodeName, endpoint.c_str());
        }
        const int n = hub.transport.read(buf, sizeof buf, 20);
        if (n <= 0) continue;                 // timeout, or closed (reopened above)
        MavCtrl* emitter = nullptr;
        {
            std::lock_guard<std::mutex> l(hub.mu);
            if (hub.rx.size() + size_t(n) > kRxLimit) hub.rx_overflow.fetch_add(uint64_t(n));
            else hub.rx.insert(hub.rx.end(), buf, buf + n);
            emitter = hub.emitter;
        }
        if (emitter) ::theia::runtime::post_info(*emitter, "rx");
    }
    hub.transport.close();
}

void MavLink::do_stop() {}

}  // namespace ara::mavlink
