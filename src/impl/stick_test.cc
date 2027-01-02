// The stick's word from the controller's frame to chair::Stick and its message, and the ride that the rider starts himself.
#include "chair/convert.hh"
#include "impl/stick_map.hh"
#include "mavcore/bench.hh"

using ara::vehicle::StickSender;
using ara::vehicle::stick_now;
using chair::Driver;

namespace {
struct W { int ahead = 0, right = 0; bool link = true, button = false, brake = false; unsigned driver = 1, n = 0; };
uint32_t word(const W& w) {
    return uint32_t(w.ahead + 1024) | uint32_t(w.right + 1024) << 11 | uint32_t(w.link) << 22 | uint32_t(w.button) << 23 |
           uint32_t(w.brake) << 24 | w.driver << 25 | w.n << 28;
}
void send(Bench& b, uint32_t w, uint32_t boot, const char* name = "STICK") {
    mav::NamedValueInt m; m.time_boot_ms = boot; m.value = int32_t(w); std::strncpy(m.name.data(), name, m.name.size()); b.rxm(m);
}
void send(Bench& b, const W& w) { send(b, word(w), b.ctl()); }
bool nothing(const chair::Stick& s, uint64_t now) {
    return !s.link && !s.button && s.ahead == 0 && s.right == 0 && s.brake_closed && s.driver == Driver::unknown && s.t_ns == now * 1000000ull;
}
}  // namespace

TEST(each_field) {
    Bench b; b.up(); b.at(1100);
    send(b, {730, -1000, true, true, false, 2, 15});
    const auto s = stick_now(b.t, b.now);
    CHECK(s.link && s.button && !s.brake_closed && s.driver == Driver::rider);
    CHECK_NEAR(s.ahead, 0.73, 1e-6); CHECK_NEAR(s.right, -1.0, 1e-6);
    CHECK(s.t_ns <= 1100000000ull && s.t_ns > 1060000000ull);      // the controller's moment, on our clock
    const Driver all[] = {Driver::unknown, Driver::nobody, Driver::rider, Driver::helper, Driver::self};
    for (unsigned d = 0; d < 5; ++d) { b.at(b.now + 20); send(b, {0, 0, true, false, true, d, d}); const auto x = stick_now(b.t, b.now); CHECK(x.driver == all[d] && x.brake_closed); }
    const auto m = chair::to(s, 9); const auto back = chair::from(m);
    CHECK(m.seq == 9 && back.link && back.button && back.ahead == s.ahead && back.right == s.right && back.driver == s.driver && !back.brake_closed && back.t_ns == s.t_ns);
}
TEST(no_stick_in_the_controller) {      // the driver and the brake are told all the same
    Bench b; b.up(); b.at(1100); send(b, {0, 0, false, false, false, 4});
    const auto s = stick_now(b.t, b.now); CHECK(!s.link && !s.button && s.driver == Driver::self && !s.brake_closed);
}
TEST(the_brake_is_known_after_a_restart) {       // this process started later than the controller's text
    Bench b; b.up(); CHECK(b.t.state().brake == Brake::UNKNOWN); b.at(1100); send(b, {0, 0, false, false, true, 1}); CHECK(b.t.state().brake == Brake::SET);
    b.at(1120); send(b, {0, 0, false, false, false, 1}); CHECK(b.t.state().brake == Brake::RELEASED);
}
TEST(stands) {
    Bench b; b.up(); b.at(1100); CHECK(!b.t.stands().told() && !b.t.stands().at(b.now));
    send(b, 1, b.ctl(), "STANDS"); CHECK(b.t.stands().told() && b.t.stands().at(b.now)); CHECK(b.t.stands().at(b.now + 250) && !b.t.stands().at(b.now + 251));
    const uint32_t old = b.ctl(); b.at(1120); send(b, 0, b.ctl(), "STANDS"); CHECK(!b.t.stands().at(b.now)); send(b, 1, old, "STANDS"); CHECK(!b.t.stands().at(b.now));      // a late one
    for (uint32_t w : {2u, 3u, 0xffffffffu, 0x80000001u, 0x10000000u}) {
        b.at(b.now + 20); send(b, 1, b.ctl(), "STANDS"); CHECK(b.t.stands().at(b.now)); b.at(b.now + 20); send(b, w, b.ctl(), "STANDS"); CHECK(!b.t.stands().at(b.now));
    }
    b.at(b.now + 20); send(b, 1, b.ctl(), "STAND"); send(b, 1, b.ctl(), "STANDSTILL"); CHECK(!b.t.stands().at(b.now)); CHECK(nothing(stick_now(b.t, b.now), b.now));      // and it is no stick
}
TEST(an_older_controller_never_stands) {        // whatever stands in the four bits above the driver
    Bench b; b.up(); b.at(1100);
    for (unsigned n = 0; n < 32; ++n) { b.at(b.now + 20); send(b, {0, 0, true, false, n > 15, 1, n & 15}); CHECK(b.t.stick().at(b.now) && !b.t.stands().told() && !b.t.stands().at(b.now)); }
}
TEST(one_line_on_each_connection) {
    mavcore::StandsNotice n; const auto old = [](const char* s) { return s && std::strstr(s, "older") != nullptr; };
    CHECK(!n.due(false, false, 0) && !n.due(true, false, 1000) && !n.due(true, false, 3999)); CHECK(old(n.due(true, false, 4000)));
    for (uint64_t t = 4010; t < 20000; t += 10) CHECK(!n.due(true, t > 9000, t));
    CHECK(!n.due(false, false, 20000)); const char* s = n.due(true, true, 20010); CHECK(s && !old(s)); CHECK(!n.due(true, false, 30000));
}
TEST(silence) {
    Bench b; b.up(); CHECK(nothing(stick_now(b.t, b.now), b.now));          // never a word
    b.at(1100); send(b, {500, 0, true, true, false, 2});
    b.at(1350); CHECK(stick_now(b.t, b.now).link); b.at(1351); CHECK(nothing(stick_now(b.t, b.now), b.now));
}
TEST(words_that_cannot_be) {
    Bench b; b.up();
    uint64_t t = 1100;
    for (uint32_t w : {0u, 0xFFFFFFFFu, word({1001, 0}), word({0, -1001}), word({0, 0, true, false, false, 5}), word({0, 0, false, true}), word({400, 0, false})}) {
        b.at(t += 20); send(b, {500, 0, true, true, false, 2}); CHECK(stick_now(b.t, b.now).link);
        b.at(t += 20); send(b, w, b.ctl()); CHECK(nothing(stick_now(b.t, b.now), b.now));
    }
}
TEST(others_words_and_late_ones) {
    Bench b; b.up(); b.at(1100); send(b, {500, 0, true, true, false, 2});
    send(b, word({0, 0}), b.ctl() + 1, "STICKS"); send(b, word({0, 0}), b.ctl() + 1, "stick"); CHECK(stick_now(b.t, b.now).button);
    send(b, word({0, 0}), b.ctl() - 30); CHECK(stick_now(b.t, b.now).button);                  // late
    b.at(1300); send(b, word({500, 0, true, true, false, 2}), 1100); b.at(1360); CHECK(nothing(stick_now(b.t, b.now), b.now));     // the same again
    b.at(1400); uint8_t f[mav::kMaxFrame]; mav::NamedValueInt m; m.time_boot_ms = 1400; m.value = int32_t(word({0, 0})); std::strcpy(m.name.data(), "STICK");
    const size_t n = mav::encode_msg(2, 1, 0, m, f); b.batch.assign(f, f + n); b.deliver(); CHECK(nothing(stick_now(b.t, b.now), b.now));   // another vehicle's
}
TEST(the_controller_starts_again) {
    Bench b; b.up(); b.at(9000); b.good(HOLD); send(b, {0, 0, true, false, false, 4}); CHECK(stick_now(b.t, b.now).link);
    b.at(9050); b.good(HOLD); send(b, word({0, 0, true, false, true, 1}), 40);      // a small date: another start, and its clock counts from there
    const auto s = stick_now(b.t, b.now); CHECK(s.brake_closed && s.driver != Driver::self);
}
TEST(the_line_is_down) {
    Bench b; b.up(); b.at(1100); send(b, {500, 0, true, true, false, 2}); b.at(8000); b.tick(); CHECK(b.t.link() == Link::DOWN); CHECK(nothing(stick_now(b.t, b.now), b.now));
}
TEST(when_it_is_sent) {
    Bench b; b.up(); StickSender q; chair::Stick s;
    CHECK(q.due(b.t, b.now, s) && !s.link); CHECK(!q.due(b.t, b.now, s));
    int sent = 0, heard = 0;
    for (uint64_t t = 1010; t <= 2000; t += 10) { b.at(t); if (t % 50 == 0) send(b, {500, 0, true, true, false, 2}); if (q.due(b.t, t, s)) { ++sent; heard += s.link; } }
    CHECK_EQ(heard, 20); CHECK(sent <= 21);
    sent = heard = 0;
    for (uint64_t t = 2010; t <= 3000; t += 10) { b.at(t); if (q.due(b.t, t, s)) { ++sent; heard += s.link; } }
    CHECK(sent == 10 && heard <= 2 && !s.link);      // silence is told ten times a second
}
TEST(the_rider_starts_it) {
    const auto guided = [](Bench& b, unsigned driver, bool brake) { b.up(); b.at(1100); b.good(GUIDED); send(b, {0, 0, true, false, brake, driver}); return b.t.engage(b.now); };
    { Bench b; CHECK(guided(b, 4, false) == Refuse::OK); b.tick(); CHECK(b.t.drive() == Drive::ENGAGING);
      b.ack(176); b.hb(GUIDED, true); b.tick(); CHECK(b.t.drive() == Drive::ACTIVE);
      b.at(1120); b.cmd(0.5f, 1); b.at(1170); for (int i = 0; i < 9; ++i) { b.ack(511); b.tick(); } CHECK(b.moving() > 0); }
    { Bench b; CHECK(guided(b, 2, false) == Refuse::MODE); }
    { Bench b; CHECK(guided(b, 1, false) == Refuse::MODE); }
    { Bench b; CHECK(guided(b, 4, true) == Refuse::MODE); }                             // the brake is on
    { Bench b; b.up(); b.at(1100); b.good(GUIDED); CHECK(b.t.engage(b.now) == Refuse::MODE); }      // no word: as before
    { Bench b; b.up(); b.at(1100); send(b, {0, 0, true, false, false, 4}); b.at(1400); b.good(GUIDED); CHECK(b.t.engage(b.now) == Refuse::MODE); }      // an old one
}
CHECK_MAIN()
