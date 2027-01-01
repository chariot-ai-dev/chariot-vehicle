// ChairSignals' state: the rules (signals::Signals), what the connector last said, and the ways to the lamps and the sounder.
#pragma once

#include <cstdint>
#include <memory>

#include "signals/output.hh"
#include "signals/signals.hh"

namespace ara::vehicle {

struct ChairSignalsState {
    signals::Signals   rules;
    signals::LinkWatch link;
    signals::Motion    motion;
    signals::State     shown;
    std::unique_ptr<signals::Lamps> lamps;
    std::unique_ptr<signals::Sounder> sounder;
    uint32_t state_period_ms = 100, sent = 0, played = 0;
    uint64_t next_ms = 0;
    bool state_holds = false, health_holds = false;   // what MavState and MavHealth say: it stands or brakes
};

}  // namespace ara::vehicle
