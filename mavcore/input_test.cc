// input_test: what the connector believes, and what it does when it cannot: the vehicle's conditions, the answers
// to its requests, the commands, the telemetry, its own parameters (on bench.hh).
#include <map>

#include "mavcore/bench.hh"
#include "mavcore/params.hh"

namespace {

int timeouts(const Bench& b, uint32_t cmd) { int n = 0; for (auto& e : b.evs) n += e.kind == Ev::ACK_TIMEOUT && e.code == cmd; return n; }
void quiet(Bench& b, uint64_t until) { while (b.now < until) { b.at(b.now + 10); b.tick(); } }

struct Params {
    std::map<std::string, std::string> kv;
    bool has(const std::string& k) const { return kv.count(k) > 0; }
    std::string str(const std::string& k) const { return kv.at(k); }
};
Config read(std::map<std::string, std::string> kv, float* hz = nullptr) {
    Config c; float h = 10; read_params(Params{std::move(kv)}, c, h); if (hz) *hz = h; return c;
}

}  // namespace

// ---- 5. the conditions of driving -------------------------------------------------------------------------

TEST(an_ekf_without_a_position_ends_driving_on_receipt) {
    Bench b; b.active(); b.at(1070); b.batching = true; b.ekf(129); b.ekf(); b.batching = false; b.deposit();   // and it is over in the same batch
    b.at(1100); b.cmd(0.5f, 2); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
    CHECK_EQ(b.count(Ev::CONDITION_LOST), 1); CHECK_EQ(b.reason(Ev::CONDITION_LOST), int(Refuse::EKF));
    CHECK(b.t.health(b.now).last_reason == Ev::CONDITION_LOST);
}

TEST(a_failsafe_status_ends_driving_and_refuses_an_engage) {
    Bench b; b.active(); b.at(1070); b.hb(GUIDED, true, 5); b.at(1100); b.cmd(0.5f, 2); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
    CHECK_EQ(b.reason(Ev::CONDITION_LOST), int(Refuse::FAILSAFE));
    Bench d; d.up(); d.at(1010); d.hb(HOLD, true, 5); CHECK(d.t.engage(d.now) == Refuse::FAILSAFE);
    d.at(1020); d.hb(HOLD, true, 4); CHECK(d.t.engage(d.now) == Refuse::OK); d.tick();
    d.at(1030); d.ack(176); d.hb(GUIDED, true, 5); d.tick();         // it comes during the handshake
    CHECK(d.t.drive() == Drive::IDLE); CHECK_EQ(d.reason(Ev::ENGAGE_FAILED), int(Refuse::FAILSAFE));
}

TEST(a_stick_channel_without_a_value_is_unknown_not_neutral) {
    for (int ch : {1, 3}) for (uint16_t none : {uint16_t(0), uint16_t(0xFFFF)}) {
        Bench b; b.up(false); b.at(1010);
        b.rc(ch == 3 ? none : 1500, ch == 1 ? none : 1500);
        CHECK(!b.t.sticks_neutral()); CHECK(b.t.arm(b.now) == Refuse::STALE_DATA);
        Bench d; d.up(); d.at(1010); d.rc(ch == 3 ? none : 1500, ch == 1 ? none : 1500);
        CHECK(d.t.engage(d.now) == Refuse::STALE_DATA);
        Bench a; a.active(); a.at(1070); a.rc(ch == 3 ? none : 1500, ch == 1 ? none : 1500);
        a.at(1100); a.cmd(0.5f, 2); a.tick();
        CHECK(a.t.drive() == Drive::IDLE); CHECK_EQ(a.count(Ev::DATA_STALE), 1); CHECK_EQ(a.moving(), 0);
        CHECK_EQ(a.cmds(176, float(HOLD)), 1);
        // on receipt: a next report that is whole again does not hide it
        Bench s; s.active(); s.at(1070); s.batching = true; s.rc(ch == 3 ? none : 1500, ch == 1 ? none : 1500); s.rc(); s.batching = false; s.deliver();
        CHECK(s.t.drive() == Drive::IDLE);
    }
    Bench m; m.active(); m.at(1070); m.rc(0xFFFF, 1900); CHECK(m.t.drive() == Drive::YIELDED);      // the other stick did move
}

TEST(a_receiver_that_goes_away_is_missed_and_none_at_all_is_not) {
    auto count = [](Bench& b, uint8_t n) {
        mav::RcChannels r; r.chancount = n; if (n) r.chan1_raw = r.chan2_raw = 1500; if (n > 2) r.chan3_raw = r.chan4_raw = 1500; b.rxm(r);
    };
    Bench b; b.active(); b.at(1070); count(b, 0); b.at(1100); b.cmd(0.5f, 2); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0);
    Bench c; c.up(); c.at(1010); count(c, 2); CHECK(c.t.engage(c.now) == Refuse::STALE_DATA);      // no throttle channel
    Bench d; d.at(1000); d.hb(HOLD, true); count(d, 0); d.ekf(); d.att(); d.tick();
    CHECK(d.t.engage(d.now) == Refuse::OK);                          // there never was one: nobody to ask
    // the connection was renewed, the receiver was not there any more
    Bench e; e.up(); e.reopen(); e.at(1100); e.tick(); e.hb(HOLD, true); count(e, 0); e.ekf(); e.att(); e.tick();
    CHECK(e.t.link() == Link::UP); CHECK(e.t.engage(e.now) == Refuse::STALE_DATA);
}

TEST(reports_expire_although_the_link_is_quiet) {
    Bench b; b.active(); b.at(1100); b.rc(); b.ekf(); b.att(); b.cmd(0.5f, 2); b.tick();
    for (uint64_t s = 1110; s <= 2700; s += 10) {
        b.at(s); if (s == 2000) { b.hb(GUIDED, true); b.att(); }
        if (s % 100 == 0) b.cmd(0.5f, uint32_t(s));
        const size_t n = b.sps().size(); b.tick();
        if (s > 2600) { CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(n), 0); } else CHECK(b.t.drive() == Drive::ACTIVE);
    }
    CHECK_EQ(b.count(Ev::DATA_STALE), 1); CHECK(b.cmds(176, float(HOLD)) >= 1);
    for (bool rc : {false, true}) {                                // each of the two by itself
        Bench c; c.active(); c.at(1100); c.rc(); c.ekf(); c.cmd(0.5f, 2); c.tick();
        for (uint64_t s = 1110; s <= 2700; s += 10) {
            c.at(s); if (s % 100 == 0) { c.cmd(0.5f, uint32_t(s)); c.att(); if (rc) c.rc(); else c.ekf(); }
            c.tick(); CHECK(c.t.drive() == (s > 2600 ? Drive::IDLE : Drive::ACTIVE));
        }
        CHECK_EQ(c.count(Ev::DATA_STALE), 1);
    }
}

// ---- 6. requests and their answers ----------------------------------------------------------------------------

TEST(a_hold_is_done_when_a_heartbeat_shows_it) {
    auto holds = [](auto&& first) {
        Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick(); b.at(1070); first(b);
        for (uint64_t s = 1080; s <= 4000; s += 10) { b.at(s); if (s == 1550) b.hb(GUIDED, true); if (s == 2550) b.hb(GUIDED, true); if (s % 50 == 0) { b.rc(); b.ekf(); } b.tick(); }
        return b.cmds(176, float(HOLD));
    };
    CHECK_EQ(holds([](Bench&) {}), 4);                               // unanswered: 0, 0.5, 1 and 2 s after the stop
    CHECK_EQ(holds([](Bench& b) { b.ack(176, 0, 1, 42); }), 4);      // the answer to someone else's
    CHECK_EQ(holds([](Bench& b) { b.ack(176, 0, 7, 191); }), 4);
    CHECK_EQ(holds([](Bench& b) { b.ack(176, 5); }), 4);             // in progress
    CHECK_EQ(holds([](Bench& b) { b.ack(176); }), 4);                // a second ACK of the GUIDED before: heartbeats say no
    // accepted, and the next heartbeat shows it: once, even without a target in the ACK
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick(); b.at(1070); b.ack(176, 0, 0, 0);
    CHECK_EQ(b.t.pending_commands(), size_t(1));
    b.at(1900); b.good(HOLD); b.tick(); CHECK_EQ(b.t.pending_commands(), size_t(0));
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 0);
}

TEST(answers_to_others_are_not_ours) {
    for (auto [sys, comp] : {std::pair<uint8_t, uint8_t>{7, 191}, {1, 42}, {7, 0}, {0, 42}}) {
        Bench b; b.engaging(); b.at(1020); b.ack(176, 4, sys, comp); b.tick();
        CHECK(b.t.drive() == Drive::ENGAGING); CHECK_EQ(b.count(Ev::ACK), 0);           // nobody denied our GUIDED
        b.ack(176, 0, sys, comp); b.hb(GUIDED, true); b.tick();
        CHECK(b.t.drive() == Drive::ENGAGING);                                           // and nobody granted it
        b.ack(176); b.tick(); CHECK(b.t.drive() == Drive::ACTIVE);
    }
}

TEST(after_a_refused_mode_the_next_try_waits_two_seconds) {
    // the controller wants 2 s without a request after a refused one, and each earlier try starts them again
    Bench b; b.engaging(); b.at(1020); b.ack(176, 4); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1);
    for (uint64_t s = 1030; s <= 3110; s += 10) {
        b.at(s); if (s % 50 == 0) b.good(HOLD);
        CHECK(b.t.engage(b.now) == Refuse::TOO_SOON); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::TOO_SOON); b.tick();
    }
    CHECK_EQ(b.cmds(176, float(GUIDED)), 1); CHECK_EQ(b.cmds(176, float(MANUAL)), 0);           // and by itself it repeats nothing
    CHECK(b.t.set_mode(HOLD, b.now) == Refuse::OK);                                            // a stop never waits
    b.tick(); b.at(3120); b.good(HOLD); CHECK(b.t.engage(b.now) == Refuse::OK);
}

TEST(the_operator_is_told_to_use_the_release_switch) {
    auto text = [](Bench& b, const char* t) { mav::Statustext m; m.severity = 2; for (size_t i = 0; t[i] && i < m.text.size(); ++i) m.text[i] = t[i]; b.rxm(m); };
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick(); CHECK(b.t.state().brake == Brake::UNKNOWN);
    b.at(1070); text(b, "Parking brake ON: self-driving ended"); b.good(HOLD);
    CHECK(b.t.state().brake == Brake::SET); CHECK_EQ(b.count(Ev::RELEASE_NEEDED), 1);
    b.at(1080); text(b, "Parking brake set. Rider: let go, centre, re-grip"); CHECK_EQ(b.count(Ev::RELEASE_NEEDED), 1);       // a reminder, no news
    // a text can get lost, so it forbids nothing: the controller refuses, and the reason is said again
    CHECK(b.t.engage(b.now) == Refuse::OK); b.tick(); b.at(1090); b.ack(176, 4);
    CHECK_EQ(b.count(Ev::RELEASE_NEEDED), 2); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1);
    b.at(1100); text(b, "Parking brake released by the radio"); CHECK(b.t.state().brake == Brake::RELEASED);
    b.at(1110); text(b, "Parking brake ON: release expired"); CHECK_EQ(b.count(Ev::RELEASE_NEEDED), 3);
    b.reopen(); b.at(1120); b.tick(); CHECK(b.t.state().brake == Brake::UNKNOWN);
    // a refusal without that text names no switch: any rover can refuse GUIDED
    Bench c; c.engaging(); c.at(1020); c.ack(176, 4); CHECK_EQ(c.count(Ev::RELEASE_NEEDED), 0); CHECK_EQ(c.count(Ev::ENGAGE_FAILED), 1);
}

TEST(a_hold_is_not_repeated_over_someone_elses_mode) {
    for (uint32_t other : {uint32_t(MANUAL), uint32_t(LOITER)}) {
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick();
    b.at(1100); b.good(other);                                       // someone took it, our HOLD was not answered
    for (uint64_t s = 1110; s < 4000; s += 10) { b.at(s); if (s % 50 == 0) b.good(other); b.tick(); }
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.t.pending_commands(), size_t(0));
    }
}

TEST(a_disarm_is_done_when_a_heartbeat_shows_it) {
    Bench b; b.up(); b.at(1010); b.t.disarm(b.now); b.at(1020); b.ack(400);
    b.at(1100); b.hb(HOLD, true); b.tick();                          // that was the ACK of the arm before
    CHECK_EQ(b.cmds(400), 2);
    b.at(1110); b.ack(400); b.at(1200); b.hb(HOLD, false); b.tick(); quiet(b, 2300);
    CHECK_EQ(b.cmds(400), 2); CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 0);
}

TEST(in_progress_extends_the_wait_and_not_for_ever) {
    Bench b; b.up(false); b.at(1010); b.t.arm(b.now); b.tick();
    for (uint64_t s = 1400; s <= 6000; s += 400) { quiet(b, s); b.good(HOLD, false); b.ack(400, 5); if (s < 3000) CHECK_EQ(timeouts(b, 400), 0); }
    CHECK_EQ(timeouts(b, 400), 1); CHECK_EQ(b.cmds(400), 1);
}

TEST(stream_requests_are_asked_one_at_a_time) {
    Bench b; b.up(); CHECK_EQ(b.cmds(511), 1);
    b.at(1010); b.tick(); CHECK_EQ(b.cmds(511), 1);
    b.ack(511, 0, 1, 42); b.tick(); CHECK_EQ(b.cmds(511), 1);        // someone else's
    std::vector<float> ids;
    for (int i = 0; i < 12; ++i) { b.ack(511, i == 2 ? 4 : 0); b.at(b.now + 10); b.tick(); }
    for (auto& g : b.got) if (g.cmd == 511) ids.push_back(g.p1);
    CHECK_EQ(ids.size(), size_t(9)); std::sort(ids.begin(), ids.end());
    CHECK(std::unique(ids.begin(), ids.end()) == ids.end());
    // one that nobody answers does not stop the others
    Bench d; d.up(); quiet(d, 1000 + 9 * 1500 + 500);
}

TEST(what_the_kernel_refuses_is_not_sent) {
    Bench b; b.up(false); b.fail = EMSGSIZE;
    const auto h = b.t.health(b.now).tx_frames;
    b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK);                 // accepted ...
    quiet(b, 1300); b.good(HOLD, false); quiet(b, 1600);
    CHECK_EQ(b.t.health(b.now).tx_frames, h);
    CHECK(b.c.transport.refused() > 0);
    CHECK_EQ(b.count(Ev::WITHDRAWN), 1); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::BUSY));     // ... and never sent
    CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 0);
    CHECK(b.c.transport.refused() < 20);                             // it is not tried at every tick
    b.fail = 0; b.got.clear(); quiet(b, 1800); CHECK_EQ(b.cmds(400), 0);
}

TEST(a_request_that_never_left_is_reported) {
    {   Bench b; b.up(false); b.blocked = true; b.at(1010); b.t.arm(b.now); b.tick(); b.at(1020); b.t.disarm(b.now); b.tick();
        CHECK_EQ(b.count(Ev::WITHDRAWN), 1); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::BUSY)); }
    {   Bench b; b.up(false); b.blocked = true; b.at(1010); b.t.arm(b.now); b.tick(); b.fail = EIO; b.at(1020); b.tick(); b.at(1030); b.tick();
        CHECK_EQ(b.count(Ev::WITHDRAWN), 1); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::LINK)); }
    {   Bench b; b.up(); b.at(1010); b.t.engage(b.now); b.at(1011); b.ekf(1); b.at(1020); b.tick();
        CHECK_EQ(b.count(Ev::WITHDRAWN), 1); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::EKF));
        CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1); CHECK_EQ(b.reason(Ev::ENGAGE_FAILED), int(Refuse::EKF)); }
    {   Bench b; b.up(false); b.at(1010); b.t.arm(b.now); b.tick(); b.at(1020); b.t.disarm(b.now); b.tick();
        CHECK_EQ(b.count(Ev::WITHDRAWN), 0); }                       // it had left
    {   Bench b; b.up(false); b.c.transport.close(); b.at(1010); b.c.service(b.t, false);
        CHECK(b.t.arm(b.now) == Refuse::LINK); }                     // a closed channel is not an OK
}

TEST(a_refusal_that_was_not_for_this_guided_still_ends_in_hold) {
    Bench b; b.engaging(); b.at(1020); b.ack(176, 4); b.tick();      // the late refusal of an earlier mode request
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1);
    b.at(1100); b.good(GUIDED); b.tick();                            // ours is granted after all
    CHECK_EQ(b.cmds(176, float(HOLD)), 1);
}

// ---- 7. the age and the order of commands -------------------------------------------------------------------------

TEST(a_command_counts_from_when_it_was_made) {
    Bench b; b.active();                                             // the last one is of 1020
    auto at = [&](uint64_t ts, uint32_t seq = 1, float v = 0.5f) { return b.t.set_cmd(TwistCmd{v, 0, ts, seq}, b.now); };
    b.at(1200); b.good(GUIDED);
    CHECK(at(0) == CmdRefuse::UNDATED); CHECK(at(1201) == CmdRefuse::FUTURE); CHECK(at(900) == CmdRefuse::EXPIRED);
    CHECK(at(1019) == CmdRefuse::ORDER); CHECK(at(1020) == CmdRefuse::ORDER);
    CHECK(at(1100) == CmdRefuse::OK);                                // 100 ms on the way
    for (uint64_t s = 1210; s < 1400; s += 10) { b.at(s); b.tick(); }
    CHECK(b.t.drive() == Drive::ACTIVE);
    b.at(1400); b.tick(); CHECK(b.t.drive() == Drive::IDLE);         // 300 ms after it was made, not after it came
    CHECK_EQ(b.reason(Ev::CMD_HOLD), 300);
}

TEST(a_late_command_does_not_look_like_a_new_one) {
    Bench b; b.active();
    b.at(1060); b.t.set_cmd(TwistCmd{0.5f, 0, 1055, 2000}, b.now);
    CHECK(b.t.set_cmd(TwistCmd{-0.5f, 0, 1050, 1000}, b.now) == CmdRefuse::ORDER);        // exactly 1000 behind
    b.at(1100); b.tick(); b.at(1150); b.tick();
    for (auto& s : b.sps()) CHECK(s.vx > 0);
    // before arming: an old sample is not a current command
    Bench d; d.up(false); d.at(1500); d.good(HOLD, false);
    d.t.set_cmd(TwistCmd{0.5f, 0, 1, 1}, d.now); CHECK(d.t.arm(d.now) == Refuse::OK);
    Bench e; e.up(false); e.at(1010); e.t.set_cmd(TwistCmd{0, 0.5f, 1009, 1}, e.now); e.steer(0, 0);
    CHECK(e.t.arm(e.now) == Refuse::CMD_NOT_ZERO);                   // whatever the other feed says
}

TEST(a_command_from_before_the_engage_does_not_drive) {
    Bench b; b.engaging(); b.at(1020); b.ack(176); b.hb(GUIDED, true); b.tick(); CHECK(b.t.drive() == Drive::ACTIVE);
    b.at(1040); CHECK(b.t.set_cmd(TwistCmd{0.5f, 0, 1019, 1}, b.now) == CmdRefuse::OK);
    b.at(1100); b.tick(); CHECK_EQ(b.moving(), 0);
    b.cmd(0.5f, 2); b.at(1150); b.tick(); CHECK(b.moving() > 0);
}

TEST(one_feed_drives_and_the_other_is_refused_visibly) {
    Bench b; b.active(); b.at(1060);
    CHECK(b.steer(-0.5f, 0) == CmdRefuse::OTHER_FEED);
    CHECK_EQ(b.count(Ev::CMD_REFUSED), 1);
    for (uint64_t s = 1070; s < 2000; s += 10) { b.at(s); if (s % 50 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); } b.steer(-0.5f, 0); b.tick(); }
    CHECK_EQ(b.count(Ev::CMD_REFUSED), 1);                           // one a second at most
    for (auto& s : b.sps()) CHECK(s.vx > 0);
    b.at(2070); b.steer(-0.5f, 0); CHECK_EQ(b.count(Ev::CMD_REFUSED), 2);
    CHECK_EQ(b.reason(Ev::CMD_REFUSED), 94);                         // with how many there were
    const auto h = b.t.health(b.now); CHECK_EQ(h.cmds_refused, uint64_t(95)); CHECK(h.last_cmd_refuse == CmdRefuse::OTHER_FEED);
    // the other feed does not keep the drive alive, and after a new engage the first one has it
    for (uint64_t s = 2080; s < 2500; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.steer(0.5f, 0); b.tick(); }
    CHECK(b.t.drive() == Drive::IDLE);
    b.at(2600); b.good(HOLD); CHECK(b.t.engage(b.now) == Refuse::OK); b.tick(); b.at(2610); b.ack(176); b.good(GUIDED); b.tick();
    b.at(2620); CHECK(b.steer(-0.5f, 0) == CmdRefuse::OK); CHECK(b.cmd(0.5f, 9) == CmdRefuse::OTHER_FEED);
}

// ---- 8. conversion, limits, parameters ----------------------------------------------------------------------------

TEST(a_steering_angle_outside_the_limit_is_no_command) {
    for (float a : {1.21f, -1.21f, 1.57079637f, 3.0f, float(NAN), float(INFINITY)}) {
        Bench b; b.engaging(); b.at(1020); b.ack(176); b.hb(GUIDED, true); b.tick();
        CHECK(b.steer(0.5f, 0.3f) == CmdRefuse::OK); b.at(1060); b.tick();
        CHECK(b.steer(0.5f, a) == CmdRefuse::INVALID);
        CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.cmds(176, float(HOLD)), 1);      // the driving feed: not one step further
        const size_t n = b.sps().size(); b.at(1110); b.tick(); CHECK_EQ(b.moving(n), 0);
    }
    Bench b; b.up(); CHECK(b.steer(0.5f, 1.2f) == CmdRefuse::OK);
}

TEST(an_invalid_or_unsupported_command_of_the_driving_feed_ends_the_drive) {
    Bench b; b.active(); b.at(1060);
    CHECK(b.t.set_cmd(TwistCmd{NAN, 0, 1060, 2}, b.now) == CmdRefuse::INVALID);
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::CMD_REFUSED), 1); CHECK(b.t.health(b.now).last_reason == Ev::CMD_REFUSED);
    b.at(1100); b.tick(); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
    for (uint32_t path : {1u, 2u, 3u}) {                             // also a stop: the chair's own form is path 3
        Bench d; d.engaging(); d.at(1020); d.ack(176); d.hb(GUIDED, true); d.tick(); d.steer(0.5f, 0); d.at(1060); d.tick();
        CHECK(d.steer(0, 0, path) == CmdRefuse::UNSUPPORTED);
        CHECK(d.t.drive() == Drive::IDLE); CHECK_EQ(d.cmds(176, float(HOLD)), 1); CHECK_EQ(d.count(Ev::CMD_REFUSED), 1);
        // not driving, or not the driving feed: refused, and no more
        Bench e; e.active(); e.at(1060); CHECK(e.steer(0, 0, path) == CmdRefuse::OTHER_FEED); CHECK(e.t.drive() == Drive::ACTIVE);
        Bench f; f.up(); CHECK(f.steer(0, 0, path) == CmdRefuse::UNSUPPORTED); CHECK_EQ(f.count(Ev::CMD_REFUSED), 1); CHECK_EQ(f.cmds(176), 0);
    }
    Config c; c.accept_ackermann = false; Bench g(c); g.up(); CHECK(g.steer(0, 0) == CmdRefuse::DISABLED);
}

TEST(a_clamped_command_keeps_its_curvature) {
    auto out = [](float v, float a) {
        Bench b; b.engaging(); b.at(1020); b.ack(176); b.hb(GUIDED, true); b.tick();
        for (; b.now < 3000;) { b.at(b.now + 10); if (b.now % 50 == 0) { b.good(GUIDED); b.steer(v, a); } b.tick(); }
        CHECK_EQ(b.count(Ev::CLAMPED), v > 1.5f ? 1 : 0);
        return check::last(b.sps());
    };
    const double curv = std::tan(0.3) / 0.6;
    auto s = out(0.5f, 0.3f); CHECK_NEAR(s.vx, 0.5, 1e-5); CHECK_NEAR(s.w, -0.5 * curv, 1e-5);
    s = out(2.0f, 0.3f);      CHECK_NEAR(s.vx, 1.5, 1e-5); CHECK_NEAR(s.w, -1.5 * curv, 1e-5);
    s = out(3.0f, 1.0f);      CHECK_NEAR(s.w, -1.0, 1e-5); CHECK_NEAR(s.vx, 0.6 / std::tan(1.0), 1e-5);
}

TEST(parameters_that_cannot_be_used_are_named) {
    CHECK(config_error(Config{}).empty()); CHECK(config_error(read({})).empty());
    float hz = 0; const Config ok = read({{"v_max", "0.8"}, {"compid", "0xBF"}, {"cmd_fresh_ms", "250"}, {"accept_ackermann", "false"}, {"state_hz", "5"}}, &hz);
    CHECK(config_error(ok).empty()); CHECK_NEAR(ok.v_max, 0.8, 1e-6); CHECK_EQ(int(ok.compid), 191); CHECK(!ok.accept_ackermann); CHECK_NEAR(hz, 5, 1e-6);
    const std::pair<const char*, const char*> bad[] = {
        {"v_max", "0"}, {"v_max", "-1"}, {"v_max", "nan"}, {"v_max", "inf"}, {"v_max", "1,0"}, {"v_max", ""}, {"omega_max", "0"},
        {"accel_max", "0"}, {"decel_max", "0"}, {"alpha_max", "-3"}, {"wheelbase", "0"}, {"wheelbase", "nan"}, {"steer_max", "1.6"},
        {"steer_max", "0"}, {"cmd_fresh_ms", "301"}, {"cmd_fresh_ms", "0"}, {"cmd_fresh_ms", "-1"}, {"cmd_fresh_ms", "4294967596"},
        {"first_cmd_ms", "10"}, {"stale_ms", "6000"}, {"down_ms", "1500"}, {"sysid", "0"}, {"sysid", "257"}, {"compid", "447"},
        {"rc_steer_ch", "9"}, {"rc_steer_ch", "3"}, {"rc_thr_ch", "259"}, {"rc_deadband", "0"}, {"rc_deadband", "500"},
        {"hz_attitude", "-1"}, {"hz_local_pos", "nan"}, {"state_hz", "0"}, {"arm_needs_position", "yes"}, {"accept_ackermann", ""}};
    for (auto& [k, v] : bad) {
        const Config c = read({{k, v}});
        if (config_error(c).find(k) == std::string::npos) std::printf("  %s = '%s' passes: '%s'\n", k, v, config_error(c).c_str());
        CHECK(config_error(c).find(k) != std::string::npos);
    }
}

TEST(with_wrong_parameters_it_shows_and_stops_but_does_not_move) {
    Config c; c.decel_max = 0;
    Bench b(c); b.up(false); CHECK_EQ(b.t.health(b.now).config_error.find("decel_max"), size_t(0));
    CHECK(b.t.arm(b.now) == Refuse::CONFIG); CHECK(b.t.engage(b.now) == Refuse::CONFIG);
    CHECK(b.t.set_mode(GUIDED, b.now) == Refuse::CONFIG); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::CONFIG);
    CHECK(b.t.set_mode(HOLD, b.now) == Refuse::OK); CHECK(b.t.disarm(b.now) == Refuse::OK);
    b.at(1010); b.t.estop(b.now); b.tick(); CHECK_EQ(b.cmds(400, 21196.0f), 1); CHECK_EQ(b.cmds(400, 0) , 1);
    int arms = 0; for (auto& g : b.got) arms += g.cmd == 400 && g.p1 > 0; CHECK_EQ(arms, 0);
    // it stops with the default values, not with the wrong one: this one would address the stop to nobody
    Config d; d.vehicle_sysid = 0;
    Bench e(d); e.up(false); CHECK(e.t.link() == Link::UP); e.at(1010); e.t.estop(e.now); e.tick();
    CHECK_EQ(e.cmds(400, 21196.0f), 1); for (auto& g : e.got) if (g.cmd) CHECK_EQ(g.sys, 1);
}

// ---- 9. old and invalid telemetry ------------------------------------------------------------------------------------

TEST(samples_that_are_not_numbers_do_not_count) {
    Bench b; b.dates = false; b.up(); CHECK(b.t.ego(b.now).valid);
    b.at(1200); b.good(HOLD); b.att(1200, NAN); b.pos(1200, INFINITY); b.tick();
    CHECK_EQ(b.t.state().att_ms, uint64_t(1000)); CHECK_EQ(b.t.state().pos_ms, uint64_t(1000));
    b.at(1510); b.good(HOLD); b.tick(); CHECK(!b.t.ego(b.now).valid);          // the good ones are too old by now
}

TEST(the_beginning_of_a_frame_does_not_hold_back_the_rest) {
    auto half = [](Bench& b) { for (uint8_t x : {0xFD, 50, 0, 0, 0, 1, 1, 253, 0, 0}) b.batch.push_back(x); };      // a STATUSTEXT that never comes
    // a takeover behind it counts within 400 ms, not when enough other bytes have come
    Bench b; b.active(); b.at(1100); b.good(GUIDED); b.cmd(0.5f, 2); b.at(1110); half(b); b.hb(MANUAL, true); b.tick(); CHECK(b.t.drive() == Drive::ACTIVE);
    for (uint64_t s = 1120; s <= 1500; s += 10) { b.at(s); if (s % 50 == 0) b.cmd(0.5f, uint32_t(s)); b.tick(); }
    CHECK(b.t.drive() == Drive::ACTIVE); b.at(1510); b.tick(); CHECK(b.t.drive() == Drive::YIELDED);
    CHECK_EQ(b.t.state().hb_ms, uint64_t(1110));                   // dated when it was read
    // what comes later, and completes the length, frees it as well: with the date of each
    Bench c; c.up(); c.at(1100); half(c); c.att(1100, 0.1f); c.at(1200); c.att(1200, 0.2f); CHECK_EQ(c.t.state().att_ms, uint64_t(1200)); CHECK_EQ(c.t.state().rx_ms, uint64_t(1200));
    Bench e; e.up(); e.at(1100); half(e); e.batching = true; e.hb(MANUAL, true); e.batching = false; e.deliver(); e.at(1200); e.att(1200, 0.1f); e.at(1300); e.att(1300, 0.1f);
    CHECK_EQ(e.t.state().hb_ms, uint64_t(1100)); CHECK_EQ(e.t.state().att_ms, uint64_t(1300));
    // such a report is no proof of a stop that left meanwhile
    Bench d; d.active(); d.at(1100); half(d); d.batching = true; d.hb(HOLD, true); d.batching = false; d.deliver(); d.at(1110); d.t.disengage(d.now);
    for (uint64_t s = 1120; s <= 1600; s += 10) { d.at(s); d.tick(); }
    CHECK_EQ(d.t.health(d.now).stops, 2u);
    // a slow port is no half frame: 280 bytes at 9600 baud take 292 ms
    Bench f; f.up(); uint8_t w[mav::kMaxFrame]; mav::Statustext m; m.severity = 2; m.text.fill('x'); const size_t n = mav::encode_msg(1, 1, 9, m, w);
    for (size_t i = 0; i < n; ++i) { f.at(1100 + 292 * i / n); f.batch.push_back(w[i]); f.deliver(); f.tick(); }
    CHECK_EQ(f.count(Ev::STATUSTEXT), 1);
}

TEST(the_same_sample_again_does_not_get_younger) {
    Bench b; b.dates = false; b.up(); b.at(1200); b.good(HOLD); b.att(1200); b.pos(1200);
    for (uint64_t s = 1300; s <= 1800; s += 100) { b.at(s); b.good(HOLD); b.att(1200); b.pos(1200); b.tick(); }
    CHECK_EQ(b.t.state().att_ms, uint64_t(1200)); CHECK_EQ(b.t.state().pos_ms, uint64_t(1200)); CHECK(!b.t.ego(b.now).valid);
}

TEST(lost_frames_are_those_of_the_configured_autopilot) {
    Bench b; mav::Heartbeat h; h.type = 6; h.autopilot = 8; h.mavlink_version = 3; uint8_t f[mav::kMaxFrame];      // a ground station is heard first
    for (uint8_t seq : {0, 50, 100}) { const size_t n = mav::encode_msg(255, 190, seq, h, f); b.batch.insert(b.batch.end(), f, f + n); }
    b.deliver(); b.up(); CHECK_EQ(b.t.health(b.now).rx.seq_gaps, uint64_t(0));
    b.seq = uint8_t(b.seq + 3); b.rc(); CHECK_EQ(b.t.health(b.now).rx.seq_gaps, uint64_t(3));
}

TEST(a_late_sample_is_dropped_and_a_wrapped_clock_goes_on) {
    Bench b; b.dates = false; b.up(); b.at(1200); b.good(HOLD); b.att(1200, 0.5f); b.pos(1200, 7); b.att(1150, 0.1f); b.pos(1150, 3); b.tick();
    CHECK_NEAR(b.t.state().yaw, 0.5, 1e-6); CHECK_NEAR(b.t.state().n, 7, 1e-6); CHECK(b.t.link() == Link::UP);
    Bench d; d.dates = false; d.at(1000); d.good(HOLD); d.att(0xFFFFFFF0u); d.pos(0xFFFFFFF0u); d.tick(); CHECK(d.t.link() == Link::UP);
    d.at(1040); d.att(24, 0.3f); d.pos(20, 9); d.tick();
    CHECK(d.t.link() == Link::UP); CHECK(d.t.ego(d.now).valid); CHECK_NEAR(d.t.ego(d.now).y, 9, 1e-6);
}

TEST(an_autopilot_that_booted_again_inherits_nothing) {
    Bench b; b.active(); b.att(100000); b.pos(100000); b.at(1070); b.att(50); b.at(1100); b.cmd(0.5f, 2); b.tick();
    CHECK_EQ(b.count(Ev::LINK_STALE), 1); CHECK_EQ(b.count(Ev::LINK_DOWN), 1);
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
    CHECK(!b.t.state().have_pos && !b.t.state().have_rc && !b.t.state().have_ekf);
    b.at(1200); b.good(HOLD); b.att(180); b.tick(); CHECK(b.t.link() == Link::UP); CHECK(b.t.drive() == Drive::IDLE);
}

TEST(position_and_attitude_of_different_moments_are_no_ego) {
    Bench b; b.up(); b.at(1400); b.good(HOLD); b.att(1400); b.tick(); CHECK(!b.t.ego(b.now).valid);     // the position is of 1000
    b.pos(1300); CHECK(b.t.ego(b.now).valid);
    b.att(1401); CHECK(!b.t.ego(b.now).valid);
}

TEST(what_the_autopilot_does_not_know_is_not_a_number) {
    Bench b; b.up(); CHECK(std::isnan(b.t.state().battery_v) && std::isnan(b.t.state().lat)); CHECK(!b.t.state().have_sys);
    mav::SysStatus s; s.voltage_battery = 65535; s.current_battery = -1; s.battery_remaining = -1; b.rxm(s);
    CHECK(b.t.state().have_sys); CHECK(std::isnan(b.t.state().battery_v) && std::isnan(b.t.state().battery_a)); CHECK_EQ(int(b.t.state().battery_pct), -1);
    s.voltage_battery = 25200; s.current_battery = -250; s.battery_remaining = 80; b.rxm(s);
    CHECK_NEAR(b.t.state().battery_v, 25.2, 1e-4); CHECK_NEAR(b.t.state().battery_a, -2.5, 1e-4); CHECK_EQ(int(b.t.state().battery_pct), 80);
}

TEST(a_lost_link_leaves_no_samples) {
    Bench b; b.up(); mav::SysStatus s; s.voltage_battery = 25200; b.rxm(s); quiet(b, 6300);
    const auto& v = b.t.state();
    CHECK(b.t.link() == Link::DOWN);
    CHECK(!v.have_hb && !v.have_att && !v.have_pos && !v.have_ekf && !v.have_rc && !v.have_sys);
    CHECK(std::isnan(v.yaw) && std::isnan(v.n) && std::isnan(v.battery_v)); CHECK_EQ(int(v.rc_count), 0);
}

CHECK_MAIN()
