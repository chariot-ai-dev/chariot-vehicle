// ChairSignals: the lamps and sounds as a Theia node. The rules are signals::Signals' (tested without Theia); this
// file feeds them from the ports of system/vehicle/package.art and sends what they decide.
#include "lib/ChairSignals.hh"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "impl/signals_map.hh"

namespace ara::vehicle {

namespace {

constexpr uint32_t kTickMs = 20;

uint64_t now_ms() {                                   // CLOCK_MONOTONIC, as ts_ms in the requests
    return uint64_t(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

// One look at everything; sends when something changed, and at the rate of state_hz.
void step(ChairSignals& node, ChairSignalsState& s) {
    const uint64_t now = now_ms();
    s.motion.holds = s.state_holds || s.health_holds;
    s.motion.link = s.link.at(now, s.rules.params().motion_ms);
    s.rules.motion(s.motion);
    const bool changed = s.rules.tick(now, s.shown);
    if (now >= s.next_ms) s.next_ms = std::max(s.next_ms + s.state_period_ms, now);     // no catching up after a pause
    else if (!changed) return;
    s.lamps->show(s.shown);
    if (s.shown.sound_seq != s.played) { s.played = s.shown.sound_seq; s.sounder->play(s.shown.sound, s.played); }
    node.broadcast_signal_out_state(signal_message(s.shown, ++s.sent, s.lamps->answering()));
}
}  // namespace

void ChairSignals::init(ChairSignalsState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    double hz = 10;
    const std::string wrong = read_signal_params(cfg, s.rules.params(), hz);
    if (!wrong.empty()) std::fprintf(stderr, "[%s] wrong parameters, the defaults are used: %s\n", kNodeName, wrong.c_str());
    s.state_period_ms = static_cast<uint32_t>(1000.0 / hz);

    const auto connect = [&](const char* what, auto make) {
        const std::string name = cfg.str(what, "none");
        auto made = make(name);
        if (made) return made;
        std::fprintf(stderr, "[%s] no %s '%s': none is connected\n", kNodeName, what, name.c_str());
        return make("none");
    };
    s.lamps = connect("lamps", signals::make_lamps);
    s.sounder = connect("sounder", signals::make_sounder);

    pg_join<SignalRequest>();
    pg_join<EgoState>();
    pg_join<MavState>();
    pg_join<MavHealth>();
    std::fprintf(stderr, "[%s] up\n", kNodeName);
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void ChairSignals::handle_info(const char* info, ChairSignalsState& s) {
    if (!info || std::strcmp(info, "tick") != 0) return;
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
    step(*this, s);
}

void ChairSignals::handle_cast(const SignalRequest& msg, ChairSignalsState& s) {
    s.rules.request(request_of(msg), now_ms());
    step(*this, s);
}

// EgoState has no time of this computer's monotonic clock: it counts from when it is read.
void ChairSignals::handle_cast(const EgoState& msg, ChairSignalsState& s) {
    s.motion.ts_ms = now_ms();
    s.motion.v = msg.speed; s.motion.x = msg.x; s.motion.y = msg.y;
    s.rules.motion(s.motion);
}

void ChairSignals::handle_cast(const MavState& msg, ChairSignalsState& s) {
    s.motion.armed = msg.armed;
    s.state_holds = holds_of(msg);
    s.link.heard(static_cast<int>(msg.link), now_ms());
}

void ChairSignals::handle_cast(const MavHealth& msg, ChairSignalsState& s) {
    s.health_holds = holds_of(msg);
    s.link.heard(static_cast<int>(msg.link), now_ms());
}

}  // namespace ara::vehicle
