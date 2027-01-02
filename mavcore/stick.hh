// stick.hh: the rider's stick as the controller reports it: NAMED_VALUE_INT "STICK", 20 times a second and with every change.
// One 32-bit word, so that all of it is of one moment. From the lowest bit on:
//   11 bits ahead + 1024, 11 bits right + 1024 (0.1 %; + = ahead, + = to the right, in reverse too), 1 link, 1 button,
//   1 parking brake, 3 driver, 1 the chair stands, 3 running number.
// The controller decides what button and push mean (who drives); this only carries it. Pure: time is given in.
#pragma once
#include <cstdint>
#include <cstring>

#include "mavproto/mav_msgs.hh"

namespace mavcore {

struct StickWord {
    enum Driver : uint8_t { UNKNOWN, NOBODY, RIDER, HELPER, SELF };
    bool   link = false;                             // the controller hears a stick without a fault
    bool   button = false, brake = true;
    bool   stands = false;                           // nothing is commanded, the IMU is still, the GPS agrees
    float  ahead = 0, right = 0;                     // -1 .. 1
    Driver driver = UNKNOWN;

    // false: no such word can come from the controller
    static bool unpack(uint32_t w, StickWord& s) {
        const int a = int(w & 2047) - 1024, r = int(w >> 11 & 2047) - 1024;
        const uint32_t d = w >> 25 & 7;
        if (a < -1000 || a > 1000 || r < -1000 || r > 1000 || d > SELF) return false;     // the word 0, too
        s.link = w >> 22 & 1; s.button = w >> 23 & 1; s.brake = w >> 24 & 1; s.driver = Driver(d); s.stands = w >> 28 & 1;
        if (!s.link && (s.button || a || r)) return false;
        s.ahead = float(a) * 1e-3f; s.right = float(r) * 1e-3f;
        return true;
    }
};

class StickReport {
public:
    static constexpr uint64_t kFreshMs = 250;        // five reports
    static constexpr int32_t kReorderMs = 2000;      // as the terminator: older than this is not late but another start

    // True: a new word. One that cannot be takes the one before it along: what the hand does now is not known.
    bool take(const mav::NamedValueInt& m, uint64_t rx_ms) {
        static constexpr char kName[10] = "STICK";
        if (std::memcmp(m.name.data(), kName, sizeof kName) != 0) return false;
        const int32_t d = int32_t(m.time_boot_ms - boot_ms_);
        if (have_ && d <= 0 && d >= -kReorderMs) return false;       // late, or the same once more: it does not get younger
        have_ = StickWord::unpack(uint32_t(m.value), word_);
        boot_ms_ = m.time_boot_ms; rx_ms_ = rx_ms; ++count_;
        return have_;
    }
    void forget() { have_ = false; }

    const StickWord* at(uint64_t now_ms) const { return have_ && now_ms >= rx_ms_ && now_ms - rx_ms_ <= kFreshMs ? &word_ : nullptr; }
    uint32_t boot_ms() const { return boot_ms_; }    // when the controller looked, on its clock
    uint32_t count() const { return count_; }

private:
    bool have_ = false;
    StickWord word_;
    uint32_t boot_ms_ = 0, count_ = 0;
    uint64_t rx_ms_ = 0;
};

}  // namespace mavcore
