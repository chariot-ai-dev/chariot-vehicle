// mav_hub.hh: what the two nodes of the process share. MavLink (its own thread) owns opening and
// reading the transport and deposits the received bytes; MavCtrl (the atomic's thread) hands them to the
// terminator and writes frames. All Theia communication is MavCtrl's.
#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>

#include "mavcore/connector.hh"

namespace ara::vehicle {

class MavCtrl;

struct MavHub {
    mavcore::Connector link;                 // the transport, the received bytes and their connection
    std::mutex mu;                           // emitter
    MavCtrl* emitter = nullptr;
    std::mutex term_mu;                      // every use of the terminator; before mu
    mavcore::Terminator* term = nullptr;     // MavCtrl's, from its init to MavLink's do_stop
    std::atomic<uint64_t> reopens{0};
    static MavHub& instance() { static MavHub h; return h; }
};

inline uint64_t steady_ms() {                // the one clock of both threads
    using namespace std::chrono;
    return uint64_t(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

}  // namespace ara::vehicle
