// odometry.hh: from the controller's position estimate to a pose that never jumps (PoseOdom of system.drive). Pure.
//
// The estimate is corrected again and again: by little with every GPS fix, by metres when it starts to trust another sensor. A
// map built with such a pose would tear. So from one sample to the next the odometry goes the way that speed and turn rate
// explain, plus what the estimate adds, up to kCreep. What is beyond stays in the offset between the two frames and is never made
// up for; it is counted in sigma instead: the map's readers must know that the two disagreed.
// While the chair stands the pose stands, whatever the GPS does to the estimate. That is no disagreement.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "chair/chair.hh"

namespace mavcore {

struct OdomSample {
    uint64_t t_ns = 0; float clock_err_ms = 0; uint32_t clock_epoch = 0;     // ClockMap's: 0 ns = not known
    uint32_t boot_ms = 0;                                                    // the time between two samples is the controller's own
    double x = 0, y = 0, heading = 0;                                        // the estimate, ENU, rear axle
    float v = 0, w = 0;
    bool stands = false;                                                     // the controller knows that the chair stands
};

class Odometry {
public:
    static constexpr double kCreepM = 0.10, kCreepRad = 0.05;        // per second: what the estimate may correct without being held back
    static constexpr double kGap = 0.5;                              // s without a sample: nobody knows the way in between, a new frame
    static constexpr double kSigmaM = 0.02, kSigmaPart = 0.03, kSigmaRad = 0.01;     // ASSUMED drift in a second: fixed, of the way, of the heading

    // first: the number of the first frame. Another one after every start of this process, or a reader joins what is not one.
    explicit Odometry(uint32_t first) : epoch_(first ? first : 1) {}

    // true: `out` is a new pose. false: the sample says nothing (no time, no number, not newer).
    bool add(const OdomSample& s, chair::PoseAt& out) {
        if (!s.t_ns || !std::isfinite(s.x + s.y + s.heading + double(s.v) + double(s.w) + double(s.clock_err_ms))) return false;
        const double dt = double(int32_t(s.boot_ms - last_.boot_ms)) * 1e-3;
        const bool fresh = !have_ || s.clock_epoch != last_.clock_epoch || dt > kGap || dt < -2.0;
        if (!fresh && (dt <= 0 || s.t_ns <= last_.t_ns)) return false;
        if (fresh) {
            if (have_) ++epoch_;
            pose_ = {s.x, s.y, chair::wrap(s.heading)};
            for (double* b : {lost_m_, lost_rad_}) std::fill(b, b + kParts, 0.0);
            have_ = true; part_ = 0; part_s_ = 0;
        } else if (s.stands) {
            age(dt);
        } else {
            // what the estimate did, seen from where it was; and what speed and turn rate explain of it
            const chair::Pose2 did = chair::compose(chair::inverse({last_.x, last_.y, last_.heading}), {s.x, s.y, s.heading});
            const double w = 0.5 * (double(last_.w) + double(s.w)), v = 0.5 * (double(last_.v) + double(s.v)), a = w * dt;
            const double si = std::fabs(a) < 1e-4 ? 1 - a * a / 6 : std::sin(a) / a, co = std::fabs(a) < 1e-4 ? a / 2 : (1 - std::cos(a)) / a;
            const double px = v * dt * si, py = v * dt * co, rx = did.x - px, ry = did.y - py, ra = chair::wrap(did.heading - a);
            // the speed between the two samples lay somewhere between theirs: that much is no correction
            const double r = std::hypot(rx, ry), m = std::min(r, (kCreepM + 0.5 * std::fabs(double(s.v) - double(last_.v))) * dt), q = r > 1e-12 ? m / r : 0;
            const double most = (kCreepRad + 0.5 * std::fabs(double(s.w) - double(last_.w))) * dt, ma = std::clamp(ra, -most, most);
            pose_ = chair::compose(pose_, {px + q * rx, py + q * ry, a + ma});
            age(dt);
            lost_m_[part_] += r - m; lost_rad_[part_] += std::fabs(ra - ma);
            held_m_ += r - m; held_rad_ += std::fabs(ra - ma);
        }
        last_ = s;
        double lm = 0, lr = 0;
        for (int i = 0; i < kParts; ++i) { lm += lost_m_[i]; lr += lost_rad_[i]; }
        out = {};
        out.t_ns = s.t_ns; out.epoch = epoch_; out.p = pose_; out.v = s.stands ? 0 : s.v; out.w = s.stands ? 0 : s.w; out.clock_err_ms = s.clock_err_ms;
        out.sigma_xy = float(kSigmaM + kSigmaPart * std::fabs(out.v) + lm); out.sigma_heading = float(kSigmaRad + lr);
        return true;
    }
    uint32_t epoch() const { return epoch_; }
    double held_m() const { return held_m_; }        // all that was held back since the start, for the log
    double held_rad() const { return held_rad_; }

private:
    void age(double dt) {
        part_s_ += dt;
        if (part_s_ >= 0.5) { part_s_ = 0; part_ = (part_ + 1) % kParts; lost_m_[part_] = lost_rad_[part_] = 0; }
    }
    static constexpr int kParts = 3;                 // half seconds: what was held back counts for 1 to 1.5 s
    bool have_ = false; uint32_t epoch_;
    OdomSample last_; chair::Pose2 pose_;
    double lost_m_[kParts] = {}, lost_rad_[kParts] = {}, part_s_ = 0, held_m_ = 0, held_rad_ = 0; int part_ = 0;
};

}  // namespace mavcore
