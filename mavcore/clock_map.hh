// clock_map.hh: the controller's clock (milliseconds since its start) on this computer's CLOCK_MONOTONIC. Pure: time is
// given in, nothing is sent from here.
//
// What is sought is offset = monotonic - boot. Two kinds of report bound it, and no bound is ever a guess:
//   - anything dated by the controller and read at R:            offset <= R - date         (it was not sent after it was read)
//   - an answer to our TIMESYNC sent at S, dated T:              offset >= S - T            (it was not dated before we asked)
// The offset lies between the two; the middle is used, half the width is the error. Both bounds wear off with time, for the two
// crystals differ. Without answers there is no lower bound: then the shortest delay seen is ASSUMED to be kDelayMost at most.
// A controller that started again gives dates that fit no offset between the bounds, or that go back: another epoch.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mavcore {

class ClockMap {
public:
    static constexpr double kDelayMost = 30.0;       // ms; a serial line with a full telemetry burst
    static constexpr double kDrift = 1e-4;           // 100 ppm between the two clocks
    static constexpr double kErrMost = 50.0;         // ms: a worse mapping is none
    static constexpr double kSlipMost = 1000.0;      // ms: a larger contradiction is another start
    static constexpr int32_t kReorderMs = 2000;      // as the terminator: older than this is not late but another start

    // A report dated boot_ms was read at mono_ms (whole milliseconds, rounded down, as the connector's clock).
    void stamp(uint32_t boot_ms, uint64_t mono_ms) {
        if (!mono_ms) return;
        if (have_ && int32_t(boot_ms - last_) < -kReorderMs) restart();
        if (!have_) { last_ = boot_ms; have_ = true; }
        if (int32_t(boot_ms - last_) > 0) { if (boot_ms < last_) ++turns_; last_ = boot_ms; }
        upper(double(mono_ms) + 1 - wide(boot_ms), mono_ms);
    }

    // The next question, or 0: none is due. mono_ms: now, before it is sent. The number goes out as ts1 and comes back.
    int64_t ask(uint64_t mono_ms) {
        if (!mono_ms) return 0;
        const uint64_t every = answers_ < 5 ? 100 : 1000;
        if (asked_ && mono_ms - asked_ms_ < every) return 0;
        asked_ms_ = mono_ms; asked_ = int64_t(mono_ms) * 1000000 + int64_t(1 + n_++ % 999999);    // others on this computer may ask, too
        return asked_;
    }
    bool due(uint64_t mono_ms) const { return mono_ms && (!asked_ || mono_ms - asked_ms_ >= (answers_ < 5 ? 100u : 1000u)); }

    // tc1, ts1 of a TIMESYNC read at mono_ms. Questions of the controller (tc1 0) and answers to others change nothing.
    void answer(int64_t tc1, int64_t ts1, uint64_t mono_ms) {
        if (tc1 <= 0 || !asked_ || ts1 != asked_ || mono_ms < asked_ms_ || mono_ms - asked_ms_ > 1000) return;
        asked_ = -1;                                 // answered once; ask() goes on by its time
        const double t = double(tc1) * 1e-6, l = double(asked_ms_) - t;
        if (have_) {                                 // the long date says how often the short one has turned over
            const double k = std::round((t - double(last_)) / 4294967296.0);
            if (k >= 0 && k < 1e6 && uint64_t(k) != turns_) { turns_ = uint64_t(k); have_hi_ = have_lo_ = false; }
        }
        if (have_hi_ && l > hi(mono_ms) + 1) {
            // Later than any offset we held. A new start adds the whole time the controller had been up; a simulator that runs
            // slower than the clock adds a little: then the bounds begin anew, and the epoch stays.
            if (l > hi(mono_ms) + kSlipMost) restart(); else { have_hi_ = have_lo_ = false; ++slips_; }
        }
        ++answers_;
        upper(double(mono_ms) + 1 - t, mono_ms);
        if (!have_lo_ || l > lo(mono_ms)) { lo_ = l; lo_ms_ = mono_ms; have_lo_ = true; }
    }

    // When the controller's boot_ms was, on our clock, and how wrong that may be. false: not known.
    bool map(uint32_t boot_ms, uint64_t now_ms, uint64_t& mono_ns, float& err_ms) const {
        if (!have_hi_ || !have_) return false;
        const double h = hi(now_ms), l = have_lo_ ? std::min(lo(now_ms), h) : h - kDelayMost;
        const double err = (h - l) / 2 + 0.5, t = wide(boot_ms) + 0.5 + (h + l) / 2;             // 0.5: the date is in whole ms
        if (!(err <= kErrMost) || !(t > 0) || t > double(now_ms) + 1 + err) return false;
        mono_ns = uint64_t(t * 1e6); err_ms = float(err);
        return true;
    }

    uint32_t epoch() const { return epoch_; }        // counts the controller's starts that were noticed
    uint32_t slips() const { return slips_; }        // how often the two clocks did not run alike
    bool asked_back() const { return have_lo_; }     // false: the error rests on kDelayMost

private:
    double hi(uint64_t now) const { return hi_ + kDrift * (double(now) - double(hi_ms_)); }
    double lo(uint64_t now) const { return lo_ - kDrift * (double(now) - double(lo_ms_)); }
    void upper(double h, uint64_t now) {
        if (have_lo_ && h < lo(now) - 1) {           // the same the other way: dated later than can be
            if (h < lo(now) - kSlipMost) { const uint32_t l = last_; restart(); last_ = l; have_ = true; } else { have_hi_ = have_lo_ = false; ++slips_; }
        }
        if (!have_hi_ || h < hi(now)) { hi_ = h; hi_ms_ = now; have_hi_ = true; }
    }
    double wide(uint32_t boot) const {               // the 32-bit milliseconds turn over after 49 days
        const int32_t d = int32_t(boot - last_);
        return double(turns_) * 4294967296.0 + double(last_) + double(d);
    }
    void restart() { have_ = have_hi_ = have_lo_ = false; turns_ = 0; answers_ = 0; ++epoch_; }
    bool have_ = false, have_hi_ = false, have_lo_ = false;
    uint32_t last_ = 0; uint64_t turns_ = 0;
    double hi_ = 0, lo_ = 0; uint64_t hi_ms_ = 0, lo_ms_ = 0;
    int64_t asked_ = 0; uint64_t asked_ms_ = 0; uint32_t n_ = 0, answers_ = 0;
    uint32_t epoch_ = 0, slips_ = 0;
};

}  // namespace mavcore
