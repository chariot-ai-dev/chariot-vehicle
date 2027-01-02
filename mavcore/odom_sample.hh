// odom_sample.hh: from the terminator's view of the vehicle to a sample of the odometry. No I/O.
#pragma once
#include "mavcore/odometry.hh"
#include "mavcore/terminator.hh"

namespace mavcore {

// e: t.ego(now), valid. t_ns stays 0 while the controller's clock is not known.
inline OdomSample odom_sample(const Terminator& t, const Ego& e, uint64_t now_ms) {
    OdomSample s;
    if (!e.valid || !t.clock().map(e.boot_ms, now_ms, s.t_ns, s.clock_err_ms)) { s.t_ns = 0; return s; }
    s.clock_epoch = t.clock().epoch(); s.boot_ms = e.boot_ms;
    // position and attitude are two reports: the heading is moved to the position's time, 20 ms of a turn are 20 mrad
    const double dt = double(int32_t(e.boot_ms - t.state().att_boot_ms)) * 1e-3;
    s.x = e.x; s.y = e.y; s.heading = e.heading + double(e.yaw_rate) * dt; s.v = e.speed; s.w = e.yaw_rate;
    const StickWord* w = t.stick().at(now_ms); s.stands = w && w->stands;
    return s;
}

}  // namespace mavcore
