// MavCtrl's state: the connector logic (mavcore::Terminator) and the publication bookkeeping.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "mavcore/odometry.hh"
#include "mavcore/terminator.hh"
#include "impl/stick_map.hh"

namespace ara::vehicle {

struct MavCtrlState {
    std::unique_ptr<mavcore::Terminator> term;
    uint32_t state_period_ms = 100;
    uint64_t last_state_ms = 0, last_health_ms = 0;
    uint32_t last_pos_boot_ms = 0; bool have_last_pos = false;
    uint32_t ego_tick = 0;
    std::unique_ptr<mavcore::Odometry> odom;
    StickSender stick; uint32_t stick_seq = 0;
    mavcore::StandsNotice stands;
    int      last_link = -1, last_drive = -1;
};

}  // namespace ara::vehicle
