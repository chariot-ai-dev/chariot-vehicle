// stick.hh: the rider's stick as the controller reports it: NAMED_VALUE_INT "STICK", 20 times a second and with every change.
// One 32-bit word, so that all of it is of one moment. From the lowest bit on:
//   11 bits ahead + 1024, 11 bits right + 1024 (0.1 %; + = ahead, + = to the right, in reverse too), 1 link, 1 button,
//   1 parking brake, 3 driver, 4 running number.
// And whether the chair stands: NAMED_VALUE_INT "STANDS", 0 or 1, as often. By its own name, because controller and connector are
// updated, and rolled back, one without the other: a controller that cannot tell never sends it, and who does not know it skips it.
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
    float  ahead = 0, right = 0;                     // -1 .. 1
    Driver driver = UNKNOWN;

    // false: no such word can come from the controller
    static bool unpack(uint32_t w, StickWord& s) {
        const int a = int(w & 2047) - 1024, r = int(w >> 11 & 2047) - 1024;
        const uint32_t d = w >> 25 & 7;
        if (a < -1000 || a > 1000 || r < -1000 || r > 1000 || d > SELF) return false;     // the word 0, too
        s.link = w >> 22 & 1; s.button = w >> 23 & 1; s.brake = w >> 24 & 1; s.driver = Driver(d);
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

// Nothing is commanded, the IMU is still, the GPS agrees. Not told, no longer told, or told in a way that cannot be: it does not stand.
class StandsReport {
public:
    static constexpr uint64_t kFreshMs = 250;
    bool take(const mav::NamedValueInt& m, uint64_t rx_ms) {
        static constexpr char kName[10] = "STANDS";
        if (std::memcmp(m.name.data(), kName, sizeof kName) != 0) return false;
        const int32_t d = int32_t(m.time_boot_ms - boot_ms_);
        if (have_ && d <= 0 && d >= -StickReport::kReorderMs) return false;
        have_ = m.value == 0 || m.value == 1; stands_ = m.value == 1;
        boot_ms_ = m.time_boot_ms; rx_ms_ = rx_ms;
        return have_;
    }
    void forget() { have_ = stands_ = false; }
    bool told() const { return have_; }              // on this connection: the controller is one that can tell
    bool at(uint64_t now_ms) const { return have_ && stands_ && now_ms >= rx_ms_ && now_ms - rx_ms_ <= kFreshMs; }

private:
    bool have_ = false, stands_ = false;
    uint32_t boot_ms_ = 0;
    uint64_t rx_ms_ = 0;
};

// One line for the log on each connection: which of the two kinds of controller this is.
class StandsNotice {
public:
    static constexpr uint64_t kWaitMs = 3000;
    const char* due(bool up, bool told, uint64_t now_ms) {
        if (!up) { up_ = said_ = false; return nullptr; }
        if (!up_) { up_ = true; since_ = now_ms; }
        if (said_ || (!told && now_ms - since_ < kWaitMs)) return nullptr;
        said_ = true;
        return told ? "the controller says when the chair stands: PoseOdom holds its place then"
                    : "the controller does not say when the chair stands (older firmware): PoseOdom follows the estimate";
    }

private:
    bool up_ = false, said_ = false;
    uint64_t since_ = 0;
};

}  // namespace mavcore
