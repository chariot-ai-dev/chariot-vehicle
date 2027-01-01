// signals_test: a case for every row and sentence of README.md. Time is a number here; nothing sleeps.
#include "signals/signals.hh"

#include <cstdlib>
#include <functional>
#include <limits>
#include <new>
#include <random>
#include <string>
#include <vector>

#include "signals/output.hh"
#include "signals/signals_c.h"
#include "test/check.hh"

using namespace signals;

static bool counting = false;
static int allocations = 0;
void* operator new(size_t n) { if (counting) ++allocations; if (void* p = std::malloc(n)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }

namespace {

const double kNan = std::numeric_limits<double>::quiet_NaN();

Request want(Source s, Turn t = Turn::None) { Request r; r.source = s; r.turn = t; return r; }

// A chair: 20 ms ticks, motion at 25 Hz while `reports`, and the sources that speak every 400 ms.
struct Bench {
    Signals sig;
    State s;
    uint64_t now = 1000000;
    bool person_on = false, drive_on = false, reports = true;
    Request person = want(Source::Person), drive = want(Source::Drive);
    Motion m;
    double noise = 0;
    std::mt19937 rng{7};
    int horns = 0, chimes = 0, beeps = 0;
    std::vector<uint64_t> horn_at, chime_at, beep_at;
    uint32_t last_sound = 0;

    explicit Bench(bool armed = true) { m.armed = armed; m.link = Link::Ok; }
    void report() {
        Motion r = m; r.ts_ms = now;
        if (noise > 0) r.v += std::normal_distribution<double>(0, noise)(rng);
        sig.motion(r);
    }
    void say(Request r) { r.ts_ms = now; sig.request(r, now); }
    void sounds() {
        if (s.sound_seq == last_sound) return;
        last_sound = s.sound_seq;
        if (s.sound == Sound::Horn) { ++horns; horn_at.push_back(now); }
        if (s.sound == Sound::Chime) { ++chimes; chime_at.push_back(now); }
        if (s.sound == Sound::Back) { ++beeps; beep_at.push_back(now); }
    }
    bool step() {
        now += 20;
        if (reports && now % 40 == 0) { m.x += m.v * 0.04; report(); }
        if (person_on && now % 400 == 0) say(person);
        if (drive_on && now % 400 == 0) say(drive);
        const bool changed = sig.tick(now, s);
        sounds();
        return changed;
    }
    void run(int ms, const std::function<void()>& each = {}) { for (int i = 0; i < ms; i += 20) { step(); if (each) each(); } }
    void speed(double to, double a) {            // ramps, like the chair
        while (std::fabs(m.v - to) > 1e-9) { m.v += std::clamp(to - m.v, -a * 0.02, a * 0.02); step(); }
    }
    int lit_edges = 0; bool was_lit = false;
    bool lit() const { return (s.left || s.right) && s.phase_ms < s.on_ms; }
    void edge() { if (lit() && !was_lit) ++lit_edges; was_lit = lit(); }
};

}  // namespace

// ---- blinkers
TEST(turn_left_and_right) {
    Bench b; b.drive_on = true; b.drive.turn = Turn::Left; b.run(1000);
    CHECK(b.s.left); CHECK(!b.s.right);
    b.drive.turn = Turn::Right; b.run(400);
    CHECK(!b.s.left); CHECK(b.s.right);
    CHECK(std::string(b.s.why) == std::string("right drive, stop stands"));
}
TEST(a_persons_wish_wins) {
    Bench b; b.drive_on = b.person_on = true; b.drive.turn = Turn::Left; b.person.turn = Turn::Right; b.run(1000);
    CHECK(b.s.right); CHECK(!b.s.left);
    b.person.turn = Turn::None; b.run(3000);                       // no wish: the chair's counts again
    CHECK(b.s.left); CHECK(!b.s.right);
}
TEST(one_and_a_half_hertz_half_on) {
    Bench b; b.drive_on = true; b.drive.turn = Turn::Left;
    while (!b.s.left) b.step();
    CHECK_EQ(b.s.phase_ms, 0u); CHECK_EQ(b.s.period_ms, 667u); CHECK_EQ(b.s.on_ms, 333u);
    int on = 0, all = 0; b.was_lit = true;
    b.run(20000, [&] { b.edge(); on += b.lit(); ++all; });
    CHECK(b.lit_edges == 29 || b.lit_edges == 30);
    CHECK_NEAR(double(on) / all, 0.5, 0.02);
}
TEST(at_least_three_blinks) {
    for (int held : {20, 300, 700, 1990}) {
        Bench b; Request r = want(Source::Person, Turn::Left); r.valid_ms = 21;     // gone at the tick after the next
        b.run(100);
        for (int i = 0; i < held; i += 20) { b.say(r); b.step(); b.edge(); }
        b.run(5000, [&] { b.edge(); });
        CHECK_EQ(b.lit_edges, 3); CHECK(!b.s.left);
    }
}
TEST(a_blink_is_finished) {                                        // after the third, too, it ends with a whole one
    Bench b; Request r = want(Source::Drive, Turn::Right); r.valid_ms = 21;
    uint64_t begun = 0;
    for (int i = 0; i < 2800; i += 20) { b.say(r); b.step(); if (!begun && b.s.right) begun = b.now; }
    while (b.s.right) b.step();
    CHECK(b.now - begun >= 5 * 667); CHECK(b.now - begun < 5 * 667 + 20);
}
TEST(the_other_side_at_once) {                                     // three blinks of the wrong side would mislead
    Bench b; b.run(100); b.say(want(Source::Person, Turn::Left)); b.step(); CHECK(b.s.left);
    b.say(want(Source::Person, Turn::Right)); b.step();
    CHECK(b.s.right); CHECK(!b.s.left); CHECK_EQ(b.s.phase_ms, 0u);
}
TEST(hazard_from_a_fault) {
    Bench b; b.person_on = b.drive_on = true; b.person.turn = Turn::Left; b.run(1000);
    b.drive.fault = true; b.run(400);
    CHECK(b.s.left); CHECK(b.s.right);
    b.drive.fault = false; b.run(3000);
    CHECK(b.s.left); CHECK(!b.s.right);                            // the turn is still wanted
}
TEST(hazard_from_the_link) {
    Bench b; b.m.armed = false; b.run(1000); CHECK(!b.s.left);
    b.m.link = Link::Lost; b.run(100);
    CHECK(b.s.left); CHECK(b.s.right); CHECK(std::string(b.s.why) == std::string("both link lost"));
    b.m.link = Link::Ok; b.run(3000); CHECK(!b.s.left); CHECK(!b.s.right);
}
TEST(no_speed_is_no_fault) {                                       // indoors there is no position, so no EgoState
    Bench b; b.run(1000); b.reports = false; int lit = 0;
    b.run(60000, [&] { lit += b.s.left || b.s.right; }); CHECK_EQ(lit, 0); CHECK(!b.s.stop);
    Bench n; n.reports = false; Motion m; m.armed = true; m.link = Link::Ok; n.sig.motion(m);      // never any at all
    n.run(60000, [&] { lit += n.s.left || n.s.right || n.s.stop; }); CHECK_EQ(lit, 0);
    n.drive_on = true; n.drive.fault = true; n.run(400); CHECK(n.s.left && n.s.right);             // a fault that is told is one
    n.drive.fault = false; n.run(3000); CHECK(!n.s.left);
    m.link = Link::Lost; n.sig.motion(m); n.step(); CHECK(n.s.left && n.s.right);                  // and so is a lost link
}
TEST(nothing_ever_heard_is_dark) {
    Bench b; b.reports = false; b.run(10000);
    CHECK(!b.s.left && !b.s.right && !b.s.stop && !b.s.tail && !b.s.back);
    CHECK_EQ(b.s.sound_seq, 0u); CHECK(std::string(b.s.why) == std::string());
}
TEST(link_watch) {
    LinkWatch w; CHECK(w.at(0, 1000) == Link::Unknown);
    w.heard(LinkWatch::Down, 100); CHECK(w.at(5000, 1000) == Link::Unknown);      // not connected yet is not lost
    w.heard(LinkWatch::Sync, 200); CHECK(w.at(200, 1000) == Link::Unknown);
    w.heard(LinkWatch::Up, 300); CHECK(w.at(1299, 1000) == Link::Ok);
    CHECK(w.at(1300, 1000) == Link::Lost);                                        // the connector itself is silent
    w.heard(LinkWatch::Up, 1400); CHECK(w.at(1400, 1000) == Link::Ok);
    w.heard(LinkWatch::Down, 1500); CHECK(w.at(1500, 1000) == Link::Lost);
    w.heard(LinkWatch::Sync, 1600); CHECK(w.at(1600, 1000) == Link::Lost);
    w.heard(LinkWatch::Up, 1700); CHECK(w.at(1700, 1000) == Link::Ok);
    LinkWatch v; v.heard(LinkWatch::Stale, 100); CHECK(v.at(100, 1000) == Link::Lost);
}

// ---- stop lamp
TEST(stop_lamp_when_it_slows) {
    Bench b; b.run(500); b.speed(1.0, 1.0); b.run(1500); CHECK(!b.s.stop);
    const uint64_t t0 = b.now; uint64_t on = 0;
    b.m.v = 1.0;
    for (double v = 1.0; v > 0.5; v -= 0.02) { b.m.v = v; b.step(); if (!on && b.s.stop) on = b.now; }     // 1 m/s2
    CHECK(on != 0); CHECK(on - t0 <= 300);
    const uint64_t end = b.now;
    while (b.s.stop) b.step();
    CHECK(b.now - end >= 500); CHECK(b.now - end <= 1000);         // the hold, and what the slope needs to settle
}
TEST(stop_lamp_not_for_coasting_or_speeding_up) {
    Bench b; b.speed(1.2, 1.0); b.run(1500);
    bool seen = false;
    for (int i = 0; i < 3000; i += 20) { b.m.v -= 0.2 * 0.02; b.step(); seen |= b.s.stop; }                // 0.2 m/s2
    b.run(600, [&] { seen |= b.s.stop; });
    while (b.m.v < 1.3) { b.m.v += 0.02; b.step(); seen |= b.s.stop; }
    CHECK(!seen);
}
TEST(stop_lamp_backwards) {                                        // slows is less speed, whichever way
    Bench b; b.speed(-0.6, 0.5); b.run(1500); CHECK(!b.s.stop);
    bool seen = false; for (double v = -0.6; v < -0.2; v += 0.012) { b.m.v = v; b.step(); seen |= b.s.stop; }
    CHECK(seen);
}
TEST(stop_lamp_without_a_gap_to_standstill) {
    Bench b; b.noise = 0.02; b.speed(1.0, 1.0); b.run(1500);
    b.run(200, [&] { b.m.v -= 0.02; });
    bool on = false, gap = false;
    while (b.m.v > 0) { b.m.v = std::max(0.0, b.m.v - 0.02); b.step(); if (b.s.stop) on = true; else if (on) gap = true; }
    b.run(5000, [&] { if (!b.s.stop) gap = true; });
    CHECK(on); CHECK(!gap);
}
TEST(stop_lamp_stands_while_armed) {
    Bench b; b.run(500); CHECK(b.s.stop); CHECK(std::string(b.s.why) == std::string("stop stands"));
    b.m.armed = false; b.run(100); CHECK(!b.s.stop);
}
TEST(stop_lamp_without_a_speed) {                                  // the controller's word, while it can be heard
    Bench b; b.reports = false; Motion m; m.armed = true; m.link = Link::Ok; b.sig.motion(m); b.run(100); CHECK(!b.s.stop);
    m.holds = true; b.sig.motion(m); b.step(); CHECK(b.s.stop); CHECK(std::string(b.s.why) == std::string("stop holds"));
    m.link = Link::Unknown; b.sig.motion(m); b.step(); CHECK(!b.s.stop);
    m.link = Link::Ok; m.armed = false; b.sig.motion(m); b.step(); CHECK(!b.s.stop);
    Bench d; d.m.holds = true; d.speed(1.0, 1.0); d.run(1500); CHECK(!d.s.stop);                   // a speed wins
    d.reports = false; d.run(1100); CHECK(d.s.stop);
}
TEST(standing_and_moving_have_a_gap) {                             // from 0.03 m/s it moves, from half of that it stands
    Bench b; b.run(1000); b.speed(0.02, 0.5); b.run(2000); CHECK(b.s.stop);
    b.speed(0.1, 0.5); b.run(2000); CHECK(!b.s.stop);
    b.speed(0.02, 0.05); b.run(3000); CHECK(!b.s.stop);
    b.speed(0.01, 0.5); b.run(2000); CHECK(b.s.stop);
}
TEST(noise_is_not_slowing) {                                       // ten minutes at each speed, 3 cm/s of noise
    for (double v : {0.3, 0.8, 1.5, -0.3}) {
        Bench b; b.noise = 0.03; b.speed(v, 0.5); b.run(2000);
        int lit = 0; b.run(600000, [&] { lit += b.s.stop; }); CHECK_EQ(lit, 0);
    }
}
TEST(noise_is_not_moving) {
    Bench b; b.noise = 0.02; b.run(1000);
    int dark = 0, back = 0; b.run(600000, [&] { dark += !b.s.stop; back += b.s.back; });
    CHECK_EQ(dark, 0); CHECK_EQ(back, 0); CHECK_EQ(b.beeps, 0);
}
TEST(slowing_is_seen_through_noise) {
    int seen = 0;
    for (unsigned k = 0; k < 50; ++k) {
        Bench b; b.rng.seed(k); b.noise = 0.03; b.speed(1.2, 1.0); b.run(1500);
        bool s = false; b.run(600, [&] { b.m.v -= 0.02; s |= b.s.stop; }); seen += s;
    }
    CHECK_EQ(seen, 50);
}
TEST(a_hole_in_the_reports_is_no_slowing) {
    Bench b; b.m.armed = false; b.speed(1.2, 1.0); b.run(1500); b.reports = false; b.run(1500);
    b.m.v = 0.4; b.reports = true; bool seen = false; b.run(2000, [&] { seen |= b.s.stop; }); CHECK(!seen);
}
TEST(a_hole_shorter_than_the_window) {                            // the speeds before and after it are no slope, either
    Signals s; State o; Motion m; m.link = Link::Ok; bool seen = false; uint64_t t = 5000;
    CHECK(s.params().set("slope_ms", 1000)); CHECK(s.params().set("motion_ms", 600));
    for (; t < 8000; t += 20) { m.ts_ms = t; m.v = 1.2; s.motion(m); s.tick(t, o); }
    for (; t < 8700; t += 20) s.tick(t, o);
    for (; t < 11000; t += 20) { m.ts_ms = t; m.v = 0.4; s.motion(m); s.tick(t, o); seen |= o.stop; }
    CHECK(!seen);
}
TEST(other_report_rates) {
    for (int every : {10, 20, 100, 200}) {
        Signals s; State o; Motion m; m.armed = true; m.link = Link::Ok; bool early = false, seen = false;
        uint64_t t = 5000;
        for (; t < 9000; t += 10) { if (t % every == 0) { m.ts_ms = t; m.v = 1.0; s.motion(m); } s.tick(t, o); early |= o.stop; }
        for (; t < 9800; t += 10) { if (t % every == 0) { m.ts_ms = t; m.v = 1.0 - double(t - 9000) * 1e-3; s.motion(m); } s.tick(t, o); seen |= o.stop; }
        CHECK(!early); CHECK(seen);
    }
}

// ---- tail light, reversing light
TEST(tail_light) {
    Bench b; b.drive_on = true; b.run(500); CHECK(!b.s.tail);
    b.drive.dark = true; b.run(400); CHECK(b.s.tail);                 // AUTO and dark
    b.drive.light = Light::Off; b.run(400); CHECK(!b.s.tail);
    b.drive.dark = false; b.drive.light = Light::On; b.run(400); CHECK(b.s.tail);
    b.person_on = true; b.person.light = Light::Off; b.run(400); CHECK(!b.s.tail);      // a person's wish wins
    b.person.light = Light::Auto; b.run(400); CHECK(b.s.tail);
}
TEST(backing_light_and_beeps) {
    Bench b; b.run(1000); b.speed(-0.3, 0.5); b.run(600); CHECK(b.s.back);
    b.beep_at.clear(); b.run(10000); CHECK_EQ(b.beep_at.size(), size_t(10));
    for (size_t i = 1; i < b.beep_at.size(); ++i) CHECK_NEAR(double(b.beep_at[i] - b.beep_at[i - 1]), 1000, 21);
    b.speed(0, 0.5); b.run(1000); CHECK(!b.s.back);
    const int n = b.beeps; b.run(3000); CHECK_EQ(b.beeps, n);
    b.speed(-0.02, 0.5); b.run(2000); CHECK(!b.s.back);            // below 0.03 m/s
    b.speed(-0.04, 0.5); b.run(2000); CHECK(b.s.back);
}
TEST(about_to_go_back) {
    Bench b; b.run(500); b.drive_on = true; b.drive.reverses = true;
    while (!b.s.back) b.step();
    CHECK(b.s.sound == Sound::Back); CHECK_EQ(b.beeps, 1);         // the first beep with the light, before it moves
}

// ---- chime
TEST(chime_after_two_seconds_then_every_four_three_times) {
    Bench b; b.drive_on = true; b.drive.waits = true; b.step();
    while (b.now % 400) b.step();
    const uint64_t t0 = b.now; b.run(60000);
    CHECK_EQ(b.chimes, 3);
    CHECK_NEAR(double(check::nth(b.chime_at, 0) - t0), 2000, 41);
    CHECK_NEAR(double(check::nth(b.chime_at, 1) - check::nth(b.chime_at, 0)), 4000, 21);
    CHECK_NEAR(double(check::nth(b.chime_at, 2) - check::nth(b.chime_at, 1)), 4000, 21);
}
TEST(chime_needs_two_seconds_in_one_piece) {
    Bench b; b.drive_on = true;
    for (int i = 0; i < 10; ++i) { b.drive.waits = true; b.run(1600); b.drive.waits = false; b.run(400); }
    CHECK_EQ(b.chimes, 0);
}
TEST(chime_not_while_it_moves) {
    Bench b; b.speed(0.5, 1.0); b.run(1000); b.drive_on = true; b.drive.waits = true; b.run(6000); CHECK_EQ(b.chimes, 0);
}
TEST(chime_again_at_another_place) {
    Bench b; b.drive_on = true; b.drive.waits = true; b.run(30000); CHECK_EQ(b.chimes, 3);
    b.drive.waits = false; b.speed(0.5, 1.0); b.run(400); b.speed(0, 1.0);          // about half a metre: the same place
    b.drive.waits = true; b.run(20000); CHECK_EQ(b.chimes, 3);
    b.drive.waits = false; b.speed(0.5, 1.0); b.run(1500); b.speed(0, 1.0);
    b.drive.waits = true; b.run(30000); CHECK_EQ(b.chimes, 6);
}
TEST(a_drifting_position_is_no_other_place) {                      // the chair stands, its position wanders
    Bench b; b.drive_on = true; b.drive.waits = true; b.run(15000); CHECK_EQ(b.chimes, 3);
    b.run(60000, [&] { b.m.x += 0.001; }); CHECK_EQ(b.chimes, 3);
}
TEST(chime_without_any_motion_report) {                            // the source says that it stands
    Bench b(false); b.reports = false; b.drive_on = true; b.drive.waits = true; b.run(30000); CHECK_EQ(b.chimes, 3);
}

// ---- horn
TEST(horn_one_press) {
    Bench b; b.person_on = true; b.person.horn_seq = 7; b.run(2000); CHECK_EQ(b.horns, 0);
    b.person.horn_seq = 8; int ms = 0; b.run(5000, [&] { ms += b.s.sound == Sound::Horn ? 20 : 0; });
    CHECK_EQ(b.horns, 1); CHECK_EQ(ms, 400);
}
TEST(horn_once_a_second_at_most) {
    Bench b; Request r = want(Source::Person); b.say(r);
    for (int i = 0; i < 50; ++i) { ++r.horn_seq; b.say(r); b.run(100); }            // ten presses a second, for 5 s
    CHECK_EQ(b.horns, 5);
    for (size_t i = 1; i < b.horn_at.size(); ++i) CHECK(b.horn_at[i] - b.horn_at[i - 1] >= 1000);
    b.run(3000); CHECK_EQ(b.horns, 5);                             // a press that came too soon is not made up for
}
TEST(horn_never_from_the_chair) {
    Bench b; b.drive_on = true; for (int i = 0; i < 10; ++i) { ++b.drive.horn_seq; b.run(1000); } CHECK_EQ(b.horns, 0);
}
TEST(horn_not_after_a_restart) {                                   // the first number heard is no press
    Bench b; b.person_on = true; b.person.horn_seq = 41; b.run(5000); CHECK_EQ(b.horns, 0);
    b.person.horn_seq = 42; b.run(1000); CHECK_EQ(b.horns, 1);
}
TEST(horn_seq_wraps) {
    Bench b; b.person_on = true; b.person.horn_seq = 0xFFFFFFFEu; b.run(1000);
    b.person.horn_seq = 0xFFFFFFFFu; b.run(2000); CHECK_EQ(b.horns, 1);
    b.person.horn_seq = 0; b.run(2000); CHECK_EQ(b.horns, 2);
    b.person.horn_seq = 1; b.run(2000); CHECK_EQ(b.horns, 3);
}
TEST(horn_seq_of_a_sender_that_starts_again) {
    Bench b; b.person_on = true; b.person.horn_seq = 5; b.run(1000);
    b.person.horn_seq = 0; b.run(2000); CHECK_EQ(b.horns, 0);
    b.person.horn_seq = 1; b.run(2000); CHECK_EQ(b.horns, 1);
}
TEST(horn_not_from_an_old_request) {
    Bench b; b.run(5000); b.say(want(Source::Person));
    Request r = want(Source::Person); r.horn_seq = 1; r.ts_ms = b.now - 1500; b.sig.request(r, b.now);
    b.run(1000); CHECK_EQ(b.horns, 0);
}

// ---- one sound at a time
TEST(horn_before_chime_before_beeps) {
    Bench b; b.drive_on = true; b.drive.waits = b.drive.reverses = true; b.run(1900); CHECK(b.beeps >= 1);
    for (int i = 0; i < 100 && !b.chimes; ++i) b.step();
    CHECK_EQ(b.chimes, 1); CHECK(b.s.sound == Sound::Chime);      // a beep was due at the same moment: left out
    b.say(want(Source::Person)); Request r = want(Source::Person); r.horn_seq = 1; b.say(r); b.step();
    CHECK(b.s.sound == Sound::Horn); CHECK_EQ(b.horns, 1);         // in the middle of the chime
    while (b.s.sound == Sound::Horn) b.step();
    b.run(1100); CHECK(b.now - b.beep_at.back() < 1100);           // and the beeps go on
}
TEST(chime_waits_for_the_horn) {
    Bench b; b.drive_on = true; b.drive.waits = true; b.say(want(Source::Person)); b.step();
    while (b.now % 400) b.step();
    b.run(1900); Request r = want(Source::Person); r.horn_seq = 1; b.say(r);
    b.run(300); CHECK(b.s.sound == Sound::Horn); CHECK_EQ(b.chimes, 0);
    b.run(300); CHECK_EQ(b.chimes, 1);
}
TEST(chime_over_a_beep) {
    Bench b; b.drive_on = true; b.drive.reverses = true; b.run(800); b.drive.waits = true; bool beep_cut = false;
    b.run(12000, [&] { beep_cut |= b.s.sound == Sound::Back && b.chimes && b.now - b.chime_at.back() < 800; });
    CHECK(b.chimes >= 2); CHECK(!beep_cut);
}

TEST(beep_never_over_another_sound) {                              // beeps are due while the horn and the chime sound
    Bench b; b.drive_on = true; b.drive.reverses = true; b.run(840); b.say(want(Source::Person));
    Request r = want(Source::Person); r.horn_seq = 1; b.say(r); int ms = 0; b.run(600, [&] { ms += b.s.sound == Sound::Horn ? 20 : 0; });
    CHECK_EQ(ms, 400); CHECK_EQ(b.horns, 1);
}

// ---- requests
TEST(a_request_is_forgotten) {
    struct { uint32_t valid; int ms; } cases[] = {{0, 1000}, {300, 300}, {1500, 1500}, {2000, 2000}, {60000, 2000}};
    for (auto& c : cases) {
        Bench b; Request r = want(Source::Drive); r.dark = true; r.valid_ms = c.valid; b.say(r);
        const uint64_t t0 = b.now; b.step(); CHECK(b.s.tail);
        while (b.s.tail) b.step();
        CHECK_EQ(int(b.now - t0), c.ms);
    }
}
TEST(a_lost_source_leaves_no_blinker_on) {
    Bench b; b.drive_on = true; b.drive.turn = Turn::Left; b.drive.valid_ms = 2000; b.run(3000); CHECK(b.s.left);
    b.drive_on = false; b.run(2000 + 667 + 20); CHECK(!b.s.left);
}
TEST(one_source_does_not_keep_the_other) {
    Bench b; b.drive_on = b.person_on = true; b.drive.turn = Turn::Left; b.run(3000);
    b.drive_on = false; b.run(2000); CHECK(!b.s.left);
}
TEST(age_counts_from_when_it_was_made) {
    Bench b; Request r = want(Source::Drive); r.dark = true; r.ts_ms = b.now - 900; b.sig.request(r, b.now);
    b.step(); CHECK(b.s.tail); b.run(100); CHECK(!b.s.tail);
    r.ts_ms = b.now - 1000; b.sig.request(r, b.now); b.step(); CHECK(!b.s.tail);
    r.ts_ms = b.now + 3600000; b.sig.request(r, b.now); b.step(); CHECK(b.s.tail); b.run(1000); CHECK(!b.s.tail);
}
TEST(nonsense_is_nothing) {
    Bench b; Request r = want(static_cast<Source>(9), Turn::Left); b.say(r); b.say(want(Source::None, Turn::Left));
    r = want(Source::Drive, static_cast<Turn>(3)); r.light = static_cast<Light>(-4); b.say(r); b.step();
    CHECK(!b.s.left && !b.s.right && !b.s.tail);
    b.run(1000); CHECK(b.s.stop); Motion m = b.m; m.v = kNan; b.reports = false; b.run(900);
    for (int i = 0; i < 20; ++i) { m.ts_ms = b.now; b.sig.motion(m); b.step(); }   // a speed that is no number is no report
    CHECK(!b.s.stop);
}

// ---- time and bookkeeping
TEST(time_jumps_back) {
    Bench b; b.drive_on = b.person_on = true; b.drive.turn = Turn::Left; b.drive.waits = b.drive.reverses = true;
    b.person.horn_seq = 3; b.run(5000); CHECK(b.s.left); CHECK(b.chimes >= 1);
    const uint32_t seq = b.s.seq, sound = b.s.sound_seq;
    b.now = 1000; b.drive_on = b.person_on = b.reports = false; b.horns = 0; b.step();
    CHECK(!b.s.left && !b.s.back && !b.s.stop); CHECK(b.s.sound == Sound::None);
    CHECK_EQ(b.s.seq, seq + 1); CHECK_EQ(b.s.sound_seq, sound);
    b.drive_on = b.person_on = b.reports = true; b.chimes = 0; b.run(4000);
    CHECK(b.s.left); CHECK(b.s.stop); CHECK_EQ(b.chimes, 1); CHECK_EQ(b.horns, 0);
    b.person.horn_seq = 4; b.run(400); CHECK_EQ(b.horns, 1);
}
TEST(time_jumps_back_motion_first) {                               // the first thing after the jump is a motion report
    Bench b; b.speed(0.5, 1.0); b.run(1000); b.now = 980; b.m.v = 0; b.m.x = 0; b.run(200); CHECK(b.s.stop); CHECK(!b.s.left);
}
TEST(time_jumps_back_while_it_slows) {
    Bench b; b.m.armed = false; b.speed(1.5, 1.0); b.run(1500); b.run(600, [&] { b.m.v -= 0.02; }); CHECK(b.s.stop);
    b.now = 980; b.m.v = 1.0; bool lit = false; b.run(2000, [&] { lit |= b.s.stop; }); CHECK(!lit);
}
TEST(time_jumps_ahead) {
    Bench b; b.drive_on = true; b.drive.turn = Turn::Left; b.run(1000); b.now += 3600000; b.drive_on = false;
    b.run(3000); CHECK(!b.s.left);
}
TEST(changed_is_told_once) {
    Bench b(false); CHECK(b.step()); CHECK(!b.step());
    b.say(want(Source::Drive, Turn::Left)); CHECK(b.step()); CHECK(!b.step());
    int n = 0; for (int i = 0; i < 4000; i += 20) n += b.step();
    CHECK_EQ(n, 2);                                                // the wish ends, then the blinker
}
TEST(tick_allocates_nothing) {
    Bench b; b.noise = 0.02; b.run(100);
    State s; Motion m = b.m; Request r = want(Source::Person, Turn::Left); r.waits = r.reverses = r.fault = true;
    allocations = 0; counting = true;
    for (int i = 0; i < 2000; ++i) { b.now += 20; m.ts_ms = r.ts_ms = b.now; r.horn_seq = uint32_t(i / 100); b.sig.motion(m); b.sig.request(r, b.now); b.sig.tick(b.now, s); }
    counting = false; CHECK_EQ(allocations, 0);
}
TEST(parameters) {
    Params p; const Params d;
    for (size_t i = 0; i < Params::kRows; ++i) {
        const auto& r = Params::rows()[i];
        CHECK(d.*r.value >= r.lo && d.*r.value <= r.hi);           // the defaults are in range
        CHECK(p.set(r.name, r.lo)); CHECK_EQ(p.*r.value, r.lo); CHECK(p.set(r.name, r.hi)); CHECK_EQ(p.*r.value, r.hi);
        for (double bad : {r.lo - 0.1, r.hi + 0.1, kNan, double(INFINITY)}) CHECK(!p.set(r.name, bad));
        CHECK_EQ(p.*r.value, r.hi);
    }
    CHECK(!p.set("no_such", 1)); CHECK(!p.set("", 1)); CHECK(!p.set(nullptr, 1));
    Bench b; CHECK(b.sig.params().set("blink_hz", 2)); b.say(want(Source::Drive, Turn::Left)); b.step(); CHECK_EQ(b.s.period_ms, 500u);
}
TEST(the_longest_reason_fits) {
    Bench b; b.noise = 0; b.speed(-0.5, 1.0); b.run(1000);
    b.drive_on = true; b.drive.turn = Turn::Right; b.drive.waits = true; b.run(400); b.speed(0, 1.0); b.run(200);
    b.drive.turn = Turn::None; b.drive.reverses = true; size_t n = 0;
    b.run(6000, [&] { n = std::max(n, std::strlen(b.s.why)); CHECK(b.s.why[47] == 0); });
    CHECK(n > 20 && n < 47);
}
TEST(no_output_connected) {
    auto l = make_lamps("none"); CHECK(l != nullptr); l->show(State()); CHECK_EQ(l->answering(), 0u); CHECK(make_lamps("spi") == nullptr);
    auto q = make_sounder("none"); CHECK(q != nullptr); q->play(Sound::Horn, 1); CHECK(make_sounder("r5f") == nullptr);
}

// ---- the C interface
TEST(c_interface) {
    void* s = sig_new(); sig_state o; sig_request r{}; sig_motion m{};
    CHECK_EQ(sig_tick(s, 0, &o), 1); CHECK_EQ(o.seq, 1u); CHECK_EQ(o.why[0], 0);
    sig_motion_in(s, &m); sig_tick(s, 10, &o); CHECK(!o.left);     // never heard of: no hazard
    r.source = SIG_PERSON; r.turn = SIG_RIGHT; r.light = 2; r.horn_seq = 1; r.ts_ms = 20;
    sig_request_in(s, &r, 20); CHECK_EQ(sig_tick(s, 20, &o), 1);
    CHECK(!o.left && o.right && o.tail && !o.stop && !o.back); CHECK_EQ(o.period_ms, 667u);
    CHECK_EQ(o.sound, int32_t(SIG_SOUND_HORN)); CHECK_EQ(o.sound_seq, 1u);      // here the first press counts
    m.ts_ms = 40; m.armed = 1; m.link_ok = 1; sig_motion_in(s, &m); sig_tick(s, 40, &o); CHECK(o.stop);
    m.link_ok = 0; m.ts_ms = 60; sig_motion_in(s, &m); sig_tick(s, 60, &o); CHECK(o.left && o.right);
    CHECK_EQ(sig_set(s, "chime_max", 1), 1); CHECK_EQ(sig_set(s, "chime_max", 11), 0); CHECK_EQ(sig_set(s, "x", 1), 0);
    sig_free(s); sig_free(nullptr);
}

CHECK_MAIN()
