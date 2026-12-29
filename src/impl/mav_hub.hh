// mav_hub.hh: what the two nodes of the process share. MavLink (its own thread) owns opening and
// reading the transport and deposits the received bytes; MavCtrl (the atomic's thread) drains them and
// writes frames. All Theia communication is MavCtrl's.
#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

#include "mavcore/transport.hh"

namespace ara::mavlink {

class MavCtrl;

struct MavHub {
    mavcore::Transport transport;            // read: MavLink; write: MavCtrl (Transport excludes write / close)
    std::mutex mu;                           // rx, emitter
    std::vector<uint8_t> rx;
    MavCtrl* emitter = nullptr;
    std::atomic<uint64_t> reopens{0};
    std::atomic<uint64_t> rx_overflow{0};    // bytes dropped because MavCtrl did not drain (never expected)
    static MavHub& instance() { static MavHub h; return h; }
};

}  // namespace ara::mavlink
