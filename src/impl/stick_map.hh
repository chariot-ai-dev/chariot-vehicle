// stick_map.hh: from the terminator's view of the stick to chair::Stick, and when it is sent. No Theia.
#pragma once
#include "chair/chair.hh"
#include "mavcore/terminator.hh"

namespace ara::vehicle {

// Nothing heard for a quarter of a second, a word that cannot be, or a controller whose clock is not known: link is false, the
// driver unknown and the brake closed.
inline chair::Stick stick_now(const mavcore::Terminator& t, uint64_t now_ms) {
    chair::Stick s;
    s.t_ns = now_ms * 1000000ull;                    // that nothing is known, is known now
    const mavcore::StickWord* w = t.stick().at(now_ms);
    uint64_t t_ns = 0; float err_ms = 0;
    if (!w || !t.clock().map(t.stick().boot_ms(), now_ms, t_ns, err_ms)) return s;
    s.t_ns = t_ns < s.t_ns ? t_ns : s.t_ns;          // the error of the clocks makes no stick of the future
    s.link = w->link; s.button = w->button; s.ahead = w->ahead; s.right = w->right; s.brake_closed = w->brake;
    switch (w->driver) {
        case mavcore::StickWord::NOBODY: s.driver = chair::Driver::nobody; break;
        case mavcore::StickWord::RIDER:  s.driver = chair::Driver::rider; break;
        case mavcore::StickWord::HELPER: s.driver = chair::Driver::helper; break;
        case mavcore::StickWord::SELF:   s.driver = chair::Driver::self; break;
        default: break;
    }
    return s;
}

// One message with each report, and ten a second while none comes
class StickSender {
public:
    bool due(const mavcore::Terminator& t, uint64_t now_ms, chair::Stick& s) {
        if (sent_ && t.stick().count() == count_ && now_ms - sent_ms_ < 100) return false;
        count_ = t.stick().count(); sent_ms_ = now_ms; sent_ = true;
        s = stick_now(t, now_ms);
        return true;
    }
private:
    bool sent_ = false;
    uint32_t count_ = 0;
    uint64_t sent_ms_ = 0;
};

}  // namespace ara::vehicle
