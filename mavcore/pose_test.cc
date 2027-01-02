// The controller's clock on ours, and the pose that never jumps.
#include <cmath>
#include <limits>

#include "mavcore/clock_map.hh"
#include "mavcore/odometry.hh"
#include "mavcore/terminator.hh"
#include "test/check.hh"

using namespace mavcore;

namespace {
// A controller that started `start` ms into our clock, at the end of a line that takes up to `most` ms each way.
struct Far {
    double start; unsigned r = 1; double most = 6, rate = 1;
    double delay() { r = r * 1103515245u + 12345u; return 0.4 + (r >> 16 & 1023) / 1023.0 * most; }
    double boot(double t) const { return (t - start) * rate; }
    void talk(ClockMap& c, double from, double to, bool answers) {
        for (double t = from; t < to; t += 40) {
            const double back = t + delay();
            c.stamp(uint32_t(uint64_t(boot(t))), uint64_t(back));
            if (const int64_t q = answers ? c.ask(uint64_t(back)) : 0) {
                const double there = back + 0.3 + delay(), again = there + delay();
                c.answer(int64_t(boot(there) * 1e6), q, uint64_t(again));
            }
        }
    }
};
void honest(const ClockMap& c, const Far& f, double now, double most) {      // the error given is never smaller than the true one
    for (double t = now - 900; t < now; t += 37.3) {
        uint64_t ns = 0; float e = 0;
        CHECK(c.map(uint32_t(uint64_t(f.boot(t))), uint64_t(now), ns, e));
        CHECK(std::fabs(double(ns) * 1e-6 - t) <= double(e) + 1e-3); CHECK(double(e) <= most);
    }
}
}  // namespace

TEST(the_clock_with_answers) {
    for (unsigned seed : {1u, 7u, 99u}) {
        ClockMap c; Far f{123456.7, seed}; uint64_t ns; float e;
        CHECK(!c.map(5, 200000, ns, e));
        f.talk(c, 200000, 203000, true); CHECK(c.asked_back()); honest(c, f, 203000, 4.5);
        f.rate = 1.00005; f.start = 203000 - (203000 - 123456.7) / f.rate;                  // crystals that differ: for ten minutes
        f.talk(c, 203000, 803000, true); honest(c, f, 803000, 4.5); CHECK_EQ(c.epoch(), 0u); CHECK_EQ(c.slips(), 0u);
    }
}
TEST(the_clock_without_answers) {
    ClockMap c; Far f{1000}; f.talk(c, 20000, 30000, false);
    CHECK(!c.asked_back()); honest(c, f, 30000, 16); uint64_t ns; float e = 0; CHECK(c.map(uint32_t(f.boot(29900)), 30000, ns, e)); CHECK(e > 14);
}
TEST(answers_that_are_not_ours) {
    ClockMap c; Far f{1000}; f.talk(c, 20000, 20100, false); const int64_t q = c.ask(20200); CHECK(q != 0); CHECK_EQ(c.ask(20210), int64_t(0));
    c.answer(0, q, 20203); c.answer(int64_t(19200) * 1000000, q + 1, 20203); c.answer(-5, q, 20203); CHECK(!c.asked_back());
    c.answer(int64_t(19201) * 1000000, q, 22000); CHECK(!c.asked_back());                   // too late to say anything
    c.answer(int64_t(19201) * 1000000, q, 20203); CHECK(c.asked_back());
    c.answer(int64_t(99201) * 1000000, q, 20203); CHECK_EQ(c.epoch(), 0u); honest(c, f, 20300, 16);   // the same question is answered once
}
TEST(the_controller_starts_again) {
    ClockMap c; Far f{1000}; f.talk(c, 20000, 25000, true); CHECK_EQ(c.epoch(), 0u);
    Far g{26000}; g.talk(c, 27000, 30000, true); CHECK_EQ(c.epoch(), 1u); honest(c, g, 30000, 4.5);
    // up so briefly before, away so long, that its date is no smaller: only the answers tell
    ClockMap d; Far a{1000}; a.talk(d, 1500, 4000, true); Far b{20000}; b.talk(d, 24000, 27000, true); CHECK_EQ(d.epoch(), 1u); honest(d, b, 27000, 4.5);
    // a pause of the line is none
    f.talk(c = ClockMap(), 20000, 25000, true); f.talk(c, 40000, 42000, true); CHECK_EQ(c.epoch(), 0u); honest(c, f, 42000, 6);
}
TEST(a_simulator_slower_than_the_clock) {
    ClockMap c; Far f{1000}; f.talk(c, 20000, 23000, true); f.start += 60; f.talk(c, 23000, 26000, true);
    CHECK_EQ(c.epoch(), 0u); CHECK(c.slips() > 0); honest(c, f, 26000, 6);
}
TEST(the_date_turns_over) {
    ClockMap c; Far f{-4294967296.0 + 30000}; f.talk(c, 28000, 34000, true); CHECK_EQ(c.epoch(), 0u); honest(c, f, 34000, 5); honest(c, f, 30400, 60);
    ClockMap late; f.talk(late, 90000, 93000, true); honest(late, f, 93000, 5);             // connected only after it had turned
}
TEST(no_time_is_no_time) {
    ClockMap c; uint64_t ns; float e; c.stamp(5, 0); CHECK(!c.map(5, 100, ns, e)); CHECK_EQ(c.ask(0), int64_t(0));
    Far f{1000}; f.talk(c, 20000, 21000, true); CHECK(!c.map(uint32_t(f.boot(21000)) + 500, 21000, ns, e));       // a date from the future
}

namespace {
struct Run {
    Odometry o{7}; double x = 3, y = 4, h = 1, t = 10; double jx = 0, jy = 0, jh = 0; chair::PoseAt p, last; double most = 0, mostr = 0; int n = 0; uint32_t clock = 0;
    OdomSample now(double v, double w) const {
        OdomSample s; s.boot_ms = uint32_t(std::llround(t * 1000)); s.t_ns = uint64_t(s.boot_ms) * 1000000 + 5000000000ull; s.clock_epoch = clock;
        const double c = std::cos(jh), k = std::sin(jh); s.x = c * x - k * y + jx; s.y = k * x + c * y + jy; s.heading = h + jh; s.v = float(v); s.w = float(w); return s;
    }
    void go(double v, double w, double secs) {
        for (int i = 0; i < int(secs / 0.04 + .5); ++i) {
            for (int k = 0; k < 40; ++k) { x += v * std::cos(h + w * .0005) * .001; y += v * std::sin(h + w * .0005) * .001; h += w * .001; } t += 0.04;
            last = p; CHECK(o.add(now(v, w), p)); if (n++) { most = std::fmax(most, std::hypot(p.p.x - last.p.x, p.p.y - last.p.y)); mostr = std::fmax(mostr, std::fabs(chair::wrap(p.p.heading - last.p.heading))); }
        }
    }
};
}  // namespace
TEST(the_pose_follows_the_estimate) {
    Run r; r.go(1.2, 0.4, 5); r.go(0.5, -1, 3); r.go(-0.4, 0.2, 4);
    CHECK_NEAR(r.p.p.x, r.x, 0.005); CHECK_NEAR(r.p.p.y, r.y, 0.005); CHECK_NEAR(chair::wrap(r.p.p.heading - r.h), 0, 0.002); CHECK_EQ(r.p.epoch, 7u); CHECK(r.p.sigma_xy < 0.05f);
}
TEST(a_jump_of_the_estimate_does_not_reach_the_pose) {
    Run r; r.go(1, 0.3, 2); const chair::PoseAt a = r.p; const double x = r.x, y = r.y, h = r.h; r.jh = 0.5; r.jx = 4 + x - std::cos(.5) * x + std::sin(.5) * y; r.jy = y - std::sin(.5) * x - std::cos(.5) * y; r.go(1, 0.3, 0.04);
    CHECK(r.p.sigma_xy > 3); CHECK(r.p.sigma_heading > 0.4f); CHECK_EQ(r.p.epoch, 7u); r.go(1, 0.3, 2);
    CHECK(r.most < 0.05); CHECK(r.mostr < 0.02); CHECK(r.p.sigma_xy < 0.06f); CHECK(r.o.held_m() > 3);
    // the way since then is the true one
    const chair::Pose2 d = chair::compose(chair::inverse(a.p), r.p.p), e = chair::compose(chair::inverse({x, y, h}), {r.x, r.y, r.h});
    CHECK_NEAR(d.x, e.x, 0.02); CHECK_NEAR(d.y, e.y, 0.02); CHECK_NEAR(d.heading, e.heading, 0.005);
}
TEST(small_corrections_come_in) {
    Run r; r.go(0, 0, 1); for (int i = 0; i < 50; ++i) { r.jx += 0.002; r.go(0, 0, 0.04); } CHECK_NEAR(r.p.p.x, r.x + 0.1, 0.005); CHECK(r.o.held_m() < 0.01);
}
TEST(another_frame) {
    Run r; r.go(1, 0, 1); r.t += 0.7; r.go(1, 0, 0.04); CHECK_EQ(r.p.epoch, 8u); CHECK_NEAR(r.p.p.x, r.x, 1e-6);
    r.clock = 1; r.go(1, 0, 0.04); CHECK_EQ(r.p.epoch, 9u); CHECK_EQ(Odometry(0).epoch(), 1u);
}
TEST(it_stands) {
    Odometry o{3}; chair::PoseAt p, at; OdomSample s; s.t_ns = 1000000000ull; s.v = 0.2f; s.x = 1; CHECK(o.add(s, p));
    const auto go = [&](double x, double h, float v, bool stands) { s.t_ns += 50000000ull; s.boot_ms += 50; s.x = x; s.heading = h; s.v = v; s.stands = stands; CHECK(o.add(s, p)); };
    go(1.01, 0, 0.2f, false); at = p;
    for (int i = 1; i <= 400; ++i) { go(1.01 - 0.002 * i, 0.0005 * i, -0.03f, true); CHECK(p.p.x == at.p.x && p.p.heading == at.p.heading && p.v == 0 && p.w == 0); }      // the estimate walks 80 cm
    CHECK(p.sigma_xy < 0.03f); CHECK_EQ(p.epoch, at.epoch);
    double x = 1.01 - 0.8; const double x0 = p.p.x; for (int i = 0; i < 20; ++i) { x += 0.02; go(x, 0.2, 0.4f, false); }      // and goes on from where it stood
    CHECK_NEAR(std::hypot(p.p.x - x0, p.p.y), 0.4, 0.06); CHECK_EQ(p.epoch, at.epoch);
}
TEST(samples_that_say_nothing) {
    Run r; r.go(1, 0, 1); chair::PoseAt q; OdomSample s = r.now(1, 0); CHECK(!r.o.add(s, q)); s.boot_ms += 40; CHECK(!r.o.add(s, q)); s.t_ns += 40000000;
    OdomSample b = s; b.t_ns = 0; CHECK(!r.o.add(b, q)); b = s; b.x = std::numeric_limits<double>::quiet_NaN(); CHECK(!r.o.add(b, q)); b = s; b.boot_ms -= 200; CHECK(!r.o.add(b, q)); CHECK(r.o.add(s, q));
}
// The connector asks and uses the answers; the questions go behind everything else and end with the link.
TEST(the_connector_asks_for_the_clock) {
    std::vector<mav::Timesync> asked; int setpoints = 0; mav::Parser far; uint8_t seq = 0; uint64_t now = 50000; bool answer = true; const uint64_t start = 41000;
    Config cfg; cfg.timesync = true; std::vector<uint8_t> back;
    auto say = [&](const auto& m) { uint8_t b[mav::kMaxFrame]; const size_t n = mav::encode_msg(1, 1, seq++, m, b); back.insert(back.end(), b, b + n); };
    Terminator t(cfg, [&](const uint8_t* d, size_t n) {
        far.feed(d, n, [&](const mav::Frame& f) {
            if (f.msgid == mav::SetPositionTargetLocalNed::ID) ++setpoints;
            if (f.msgid != mav::Timesync::ID) return;
            auto m = mav::Timesync::unpack(f.payload); CHECK_EQ(m.tc1, int64_t(0)); asked.push_back(m);
            if (answer) { m.tc1 = int64_t(now - start) * 1000000 + 1000; say(m); } }); }, nullptr);
    for (; now < 51000; now += 10) t.tick(now);
    CHECK(asked.empty());                            // nobody there
    auto run = [&](uint64_t until, bool talk) {
        for (; now < until; now += 10) {
            if (talk && now % 1000 == 0) { mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = HOLD; say(h); }
            if (talk && now % 40 == 0) { mav::Attitude a; a.time_boot_ms = uint32_t(now - start); say(a); }
            const std::vector<uint8_t> q = std::move(back); back.clear();
            if (!q.empty()) t.on_bytes(q.data(), q.size(), now);
            t.tick(now);
        } };
    run(54000, true); CHECK(asked.size() >= 6 && asked.size() <= 9); CHECK(t.clock().asked_back());
    uint64_t ns = 0; float e = 0; CHECK(t.clock().map(uint32_t(now - start - 40), now, ns, e)); CHECK_NEAR(double(ns) * 1e-6, double(now - 40), double(e) + 0.001); CHECK(e < 7);
    CHECK_EQ(t.clock().epoch(), 0u); CHECK_EQ(setpoints, 0);
    answer = false; run(70000, false); const size_t n = asked.size(); run(75000, false); CHECK_EQ(asked.size(), n);
}
CHECK_MAIN()
