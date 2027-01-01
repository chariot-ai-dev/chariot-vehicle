// signals_map_test: what ChairSignals makes of its messages and parameters. The node itself is tested under the
// supervisor (chariot, tests/signals).
#include <map>

#include "impl/signals_map.hh"
#include "test/check.hh"

using namespace ara::vehicle;

namespace {
struct Given {
    std::map<std::string, std::string> kv;
    bool has(const std::string& k) const { return kv.count(k) != 0; }
    std::string str(const std::string& k) const { return kv.at(k); }
};
}  // namespace

TEST(request) {
    SignalRequest m{};
    m.ts_ms = 1ull << 40; m.source = system_signals_SignalSource_SignalSource_SIGNAL_SRC_DRIVE;
    m.turn = system_signals_SignalTurn_SignalTurn_SIGNAL_TURN_RIGHT; m.light = system_signals_SignalLight_SignalLight_SIGNAL_LIGHT_ON;
    m.waits = true; m.dark = true; m.horn_seq = 9; m.valid_ms = 700;
    const auto r = request_of(m);
    CHECK(r.ts_ms == m.ts_ms && r.source == signals::Source::Drive && r.turn == signals::Turn::Right && r.light == signals::Light::On);
    CHECK(r.waits && !r.fault && r.dark && !r.reverses && r.horn_seq == 9 && r.valid_ms == 700);
    m.fault = m.reverses = true; m.waits = m.dark = false; const auto q = request_of(m);
    CHECK(!q.waits && q.fault && !q.dark && q.reverses);
}
TEST(holds) {
    MavState m{}; CHECK(!holds_of(m));
    m.mode = 4; CHECK(!holds_of(m)); m.samples = 1; CHECK(holds_of(m));                       // HOLD, once it is known
    m.mode = 15; CHECK(!holds_of(m)); m.parking_brake = static_cast<decltype(m.parking_brake)>(1); CHECK(holds_of(m));
    m = MavState{}; m.samples = 1; m.sticks_neutral = true; CHECK(!holds_of(m));              // MANUAL
    m.samples = 1 | 64; CHECK(!holds_of(m)); m.rc_channels = 8; CHECK(holds_of(m)); m.sticks_neutral = false; CHECK(!holds_of(m));
    MavHealth h{}; CHECK(!holds_of(h)); h.stops = 2; CHECK(holds_of(h)); h.stops = 0;
    h.drive = static_cast<decltype(h.drive)>(5); CHECK(holds_of(h));
}
TEST(state) {
    signals::State s; s.ts_ms = 1ull << 40; s.seq = 5; s.right = s.stop = s.tail = true; s.sound = signals::Sound::Back;
    s.sound_seq = 3; s.period_ms = 667; s.on_ms = 333; s.phase_ms = 20; std::strcpy(s.why, "right drive");
    const auto m = signal_message(s, 77, 2);
    CHECK(m.ts_ms == s.ts_ms && m.seq == 77 && !m.left && m.right && m.stop && m.tail && !m.back);
    CHECK(m.sound == system_signals_SignalSound_SignalSound_SIGNAL_SOUND_BACK && m.sound_seq == 3);
    CHECK(m.period_ms == 667 && m.on_ms == 333 && m.phase_ms == 20 && std::string(m.why) == "right drive" && m.outputs == 2);
}
TEST(parameters) {
    signals::Params p; double hz = 10;
    CHECK(read_signal_params(Given{{{"blink_hz", "1.2"}, {"chime_max", "1"}, {"state_hz", "20"}}}, p, hz).empty());
    CHECK_EQ(p.blink_hz, 1.2); CHECK_EQ(p.chime_max, 1.0); CHECK_EQ(hz, 20.0);
    const auto wrong = read_signal_params(Given{{{"horn_ms", "0"}, {"beep_ms", "nan"}, {"place_m", "1 m"}, {"stop_decel", ""}, {"state_hz", "0"}}}, p, hz);
    for (const char* n : {"horn_ms", "beep_ms", "place_m", "stop_decel", "state_hz"}) CHECK(wrong.find(n) != std::string::npos);
    CHECK_EQ(p.horn_ms, 400.0); CHECK_EQ(p.beep_ms, 200.0); CHECK_EQ(p.place_m, 1.0); CHECK_EQ(hz, 20.0);
}
CHECK_MAIN()
