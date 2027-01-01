// signals_map.hh: between the messages and the rules of signals/signals.hh, and the node's parameters. No I/O.
#pragma once
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>

#include "lib/ChairSignals.hh"
#include "signals/signals.hh"

namespace ara::vehicle {

inline signals::Request request_of(const SignalRequest& m) {
    signals::Request r;
    r.ts_ms = m.ts_ms;
    r.source = static_cast<signals::Source>(static_cast<int>(m.source));
    r.turn = static_cast<signals::Turn>(static_cast<int>(m.turn));
    r.waits = m.waits; r.fault = m.fault; r.dark = m.dark; r.reverses = m.reverses;
    r.light = static_cast<signals::Light>(static_cast<int>(m.light));
    r.horn_seq = m.horn_seq; r.valid_ms = m.valid_ms;
    return r;
}

// What the connector says about standing or braking when there is no speed: HOLD, the parking brake, sticks let go in MANUAL,
// a stop that is under way. A report that has not come (MavState.samples) says nothing.
inline bool holds_of(const MavState& m) {
    const bool mode = m.samples & 1, rc = m.samples & 64;
    return (mode && m.mode == 4) || (mode && m.mode == 0 && rc && m.rc_channels > 0 && m.sticks_neutral) ||
           static_cast<int>(m.parking_brake) == 1;
}
inline bool holds_of(const MavHealth& m) { return static_cast<int>(m.drive) == 5 || m.stops != 0; }

inline SignalState signal_message(const signals::State& s, uint32_t seq, uint32_t outputs) {
    SignalState m{};
    m.ts_ms = s.ts_ms; m.seq = seq;
    m.left = s.left; m.right = s.right; m.stop = s.stop; m.tail = s.tail; m.back = s.back;
    m.sound = static_cast<decltype(m.sound)>(static_cast<int>(s.sound)); m.sound_seq = s.sound_seq;
    m.period_ms = s.period_ms; m.on_ms = s.on_ms; m.phase_ms = s.phase_ms;
    static_assert(sizeof m.why == sizeof s.why, "why");
    std::memcpy(m.why, s.why, sizeof m.why);
    m.outputs = outputs;
    return m;
}

// The parameters over the defaults. What is wrong is left at its default and named in the answer. P is Theia's NodeParams.
template <class P>
std::string read_signal_params(const P& p, signals::Params& out, double& state_hz) {
    std::string wrong;
    auto number = [&](const char* name, auto take) {
        if (!p.has(name)) return;
        const std::string s = p.str(name);
        char* end = nullptr; errno = 0;
        const double v = std::strtod(s.c_str(), &end);
        if (s.empty() || *end || errno || !take(v)) wrong += std::string(wrong.empty() ? "" : ", ") + name + " = '" + s.substr(0, 20) + "'";
    };
    for (size_t i = 0; i < signals::Params::kRows; ++i) {
        const char* name = signals::Params::rows()[i].name;
        number(name, [&](double v) { return out.set(name, v); });
    }
    number("state_hz", [&](double v) { if (!(v >= 1 && v <= 50)) return false; state_hz = v; return true; });
    return wrong;
}

}  // namespace ara::vehicle
