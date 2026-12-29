// MavLink: the byte channel's thread. Opens MavCtrl's `endpoint`, reads, deposits the bytes for MavCtrl
// and wakes it; opens the device at most once a second. It never writes and never speaks Theia.
#include "lib/MavLink.hh"

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "GenServer.hh"
#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "impl/mav_hub.hh"
#include "lib/MavCtrl.hh"

namespace ara::vehicle {

void MavLink::do_start() {}

void MavLink::do_loop() {
    auto& hub = MavHub::instance();
    const std::string endpoint =
        ::theia::runtime::get_config().node("mav_ctrl").str("endpoint", "serial:/dev/ttyRPMSG0");
    std::fprintf(stderr, "[%s] endpoint %s\n", kNodeName, endpoint.c_str());
    uint8_t buf[4096];
    bool was_open = false, said = false;
    uint64_t opened = 0;
    auto wait = [&](uint64_t until) { while (!stop_requested() && steady_ms() < until) std::this_thread::sleep_for(std::chrono::milliseconds(20)); };
    uint64_t conn = 0;                    // which connection the bytes come from; only this thread opens one
    while (!stop_requested()) {
        if (!hub.link.transport.is_open()) {
            if (was_open) { std::fprintf(stderr, "[%s] %s closed\n", kNodeName, endpoint.c_str()); was_open = false; }
            if (opened) wait(opened + 1000);      // a device that opens and hangs up at once is no busy loop
            if (stop_requested()) break;
            opened = steady_ms();
            std::string err;
            if (!hub.link.transport.open(endpoint, &err)) {
                if (!said) { std::fprintf(stderr, "[%s] cannot open: %s (retrying every second)\n", kNodeName, err.c_str()); said = true; }
                continue;
            }
            conn = hub.link.transport.connection();
            hub.reopens.fetch_add(1);
            was_open = true; said = false;
            std::fprintf(stderr, "[%s] %s open\n", kNodeName, endpoint.c_str());
        }
        const int n = hub.link.transport.read(buf, sizeof buf, 20);
        if (n <= 0) continue;                 // timeout, or closed (reopened above)
        hub.link.received(conn, steady_ms(), buf, size_t(n));
        MavCtrl* emitter = nullptr;
        {
            std::lock_guard<std::mutex> l(hub.mu);
            emitter = hub.emitter;
        }
        if (emitter) ::theia::runtime::post_info(*emitter, "rx");
    }
    // stop() has called do_stop by now, or is about to: the last HOLD leaves before the channel closes
    for (;;) {
        { std::lock_guard<std::mutex> one(hub.term_mu); if (!hub.term) break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    hub.link.transport.close();
}

// The process ends. MavCtrl has no hook of its own for that (the generated terminate() is empty), and it has
// ended, or takes its last messages now: the lock and term = nullptr keep it out from here on. Whoever drives is
// stopped while the channel is still open; then the tick that is still scheduled goes, since MavCtrl goes next.
void MavLink::do_stop() {
    auto& hub = MavHub::instance();
    hub.link.transport.cancel();
    MavCtrl* emitter = nullptr;
    {
        std::lock_guard<std::mutex> one(hub.term_mu);
        if (hub.term) hub.link.shutdown(*hub.term, 100);
        hub.term = nullptr;
        std::lock_guard<std::mutex> l(hub.mu);
        emitter = hub.emitter; hub.emitter = nullptr;
    }
    if (emitter && ::theia::runtime::process_timers_if_set()) ::theia::runtime::process_timers().cancel_all(*emitter);
}

}  // namespace ara::vehicle
