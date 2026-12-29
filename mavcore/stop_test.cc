// stop_test: who has the chair, and what still leaves the connector after a stop (on bench.hh).
#include "mavcore/bench.hh"

// ---- 1. a stop beats old motion -----------------------------------------------------------------------

TEST(estop_after_a_blocked_channel_is_the_first_thing_that_leaves) {
    for (uint64_t last : {uint64_t(1350), uint64_t(2600), uint64_t(6000)}) {
        Bench b; b.active(); b.drive_blocked(last);
        b.at(last + 50); b.t.estop(b.now); b.tick();
        b.blocked = false; b.tick();
        CHECK(b.got.size() >= 3);
        if (b.got.size() < 3) continue;
        CHECK(is_disarm(check::nth(b.got, 0), true)); CHECK(is_hold(check::nth(b.got, 1)));
        CHECK_EQ(b.moving(), 0); CHECK(!b.sps().empty());          // the zero follows, nothing that moves
        for (auto& g : b.got) if (g.cmd) { CHECK_EQ(g.sys, 1); CHECK_EQ(g.comp, 1); }
        CHECK_EQ(b.c.transport.drops(), uint64_t(0));
    }
}

TEST(every_end_of_driving_drops_the_motion_that_has_not_left) {
    const std::vector<std::pair<const char*, void (*)(Bench&)>> ends = {
        {"disengage", [](Bench& b) { b.t.disengage(b.now); }},
        {"disarm", [](Bench& b) { b.t.disarm(b.now); }},
        {"set_mode HOLD", [](Bench& b) { b.t.set_mode(HOLD, b.now); }},
        {"sticks", [](Bench& b) { b.rc(1800); }},
        {"mode", [](Bench& b) { b.hb(MANUAL, true); }},
        {"disarmed", [](Bench& b) { b.hb(GUIDED, false); }},
        {"commands stop", [](Bench& b) { for (int i = 0; i < 40; ++i) { b.at(b.now + 10); if (i % 5 == 0) b.good(GUIDED); b.tick(); } }},
        {"link stale", [](Bench& b) { for (int i = 0; i < 160; ++i) { b.at(b.now + 10); if (i % 5 == 0) b.cmd(0.5f, uint32_t(b.now)); b.tick(); } }},
    };
    for (auto& [name, end] : ends) {
        Bench b; b.active(); b.drive_blocked(2600);
        b.at(2650); end(b); b.tick();
        CHECK(b.t.drive() != Drive::ACTIVE);
        b.blocked = false; b.tick();
        for (int i = 0; i < 30; ++i) { b.at(b.now + 10); b.tick(); }
        if (b.moving() != 0) std::printf("  after '%s': %d moving setpoints\n", name, b.moving());
        CHECK_EQ(b.moving(), 0);
        const std::string n = name;
        if (n != "mode" && n != "disarmed") {                      // the operator's mode is left alone
            CHECK(b.cmds(176, float(HOLD)) >= 1);
            size_t hold = 0, sp = b.got.size();
            for (size_t i = b.got.size(); i-- > 0;) { if (is_hold(b.got[i])) hold = i; if (b.got[i].id == 84) sp = i; }
            CHECK(hold < sp);
        }
        if (n == "disarm") CHECK(is_disarm(check::nth(b.got, 0), false) || is_hold(check::nth(b.got, 0)));
    }
}

TEST(a_channel_that_opens_again_gets_one_current_setpoint) {
    Bench b; b.active(); b.drive_blocked(2600);
    b.at(2610); b.tick();
    b.blocked = false; b.tick();
    CHECK(b.sps().size() <= 1);                                    // not the 31 of the last 1.5 s
}

TEST(a_setpoint_is_made_when_it_can_leave) {
    for (uint64_t late : {uint64_t(1605), uint64_t(1900)}) {       // the control thread hung: nobody renewed or withdrew it
        Bench b; b.active(); b.drive_blocked(1500);
        b.blocked = false; b.at(late); b.tick();
        CHECK_EQ(b.sps().size(), size_t(1)); CHECK_EQ(b.moving(), late == 1605 ? 1 : 0);     // one of now, or the zero of a stop
        CHECK_EQ(check::nth(b.sps(), 0).date, late == 1605 ? 1500u : 1900u);
    }
}

TEST(a_half_sent_setpoint_is_not_valid_after_a_stop) {
    for (long cut : {1L, 10L, 40L, 64L}) {
        Bench b; b.active();
        b.at(1100); b.short_left = cut; b.good(GUIDED); b.cmd(0.5f, 2); b.tick();       // `cut` bytes of it leave
        b.at(1150); b.t.estop(b.now); b.tick();
        b.short_left = -1; b.tick();
        CHECK_EQ(b.moving(), 0);
        CHECK(!b.got.empty() && is_disarm(check::nth(b.got, 0), true));        // and the frames after it are whole
        CHECK_EQ(b.cmds(176, float(HOLD)), 1);
        Bench d; d.active();
        d.at(1100); d.short_left = cut; d.good(GUIDED); d.cmd(0.5f, 2); d.tick();
        d.at(1110); d.t.disengage(d.now); d.short_left = -1; d.tick();
        CHECK_EQ(d.moving(), 0); CHECK_EQ(d.cmds(176, float(HOLD)), 1);
    }
}

TEST(a_setpoint_never_outlives_its_command) {
    Bench b; b.active();                                           // the command is of 1020
    for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); b.blocked = s >= 1250; if (s % 50 == 0) b.good(GUIDED); b.tick(); }
    const size_t n = b.sps().size();
    b.blocked = false; b.at(1325); b.tick();                  // 25 ms old, its command 305 ms
    CHECK_EQ(b.moving(n), 0);
}

TEST(short_writes_and_a_blocked_queue_keep_frames_whole) {
    Bench b; b.active();
    for (uint64_t s = 1060; s <= 3000; s += 10) {
        b.at(s); b.short_left = (s / 10) % 7 ? 9 : 0;              // 9 bytes at most per tick: slower than we produce
        if (s % 50 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); }
        b.tick();
    }
    b.t.estop(b.now); b.tick(); b.short_left = -1;
    const size_t n = b.got.size(); b.tick();
    CHECK(b.got.size() > n && is_disarm(b.got[n], true));
    CHECK(b.sps().size() > 0);
    CHECK_EQ(b.rx.stats().seq_gaps, b.t.health(b.now).withdrawn);    // what did not arrive whole is what we withdrew
}

TEST(a_stop_waits_for_the_channel_and_is_not_used_up) {
    Bench b; b.active(); b.drive_blocked(1500);
    b.at(1510); b.t.disengage(b.now);
    for (; b.now < 5000; b.now += 10) { if (b.now % 50 == 0) b.good(GUIDED); b.tick(); }
    CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 0);                         // it never left: no answer is overdue
    b.blocked = false; b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(176), 1); CHECK_EQ(b.moving(), 0);
}

TEST(a_superseded_request_never_leaves) {
    Bench b; b.up(); b.blocked = true;
    b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK); b.tick();
    b.at(1020); b.t.disengage(b.now); b.tick();
    b.blocked = false; b.got.clear(); b.tick();
    CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
    Bench d; d.up(false); d.blocked = true;
    d.at(1010); CHECK(d.t.arm(d.now) == Refuse::OK); d.tick();
    d.at(1020); d.t.disarm(d.now); d.tick();
    d.blocked = false; d.got.clear(); d.tick();
    int arms = 0, disarms = 0; for (auto& g : d.got) { arms += g.cmd == 400 && g.p1 > 0.5f; disarms += is_disarm(g, false); }
    CHECK_EQ(arms, 0); CHECK_EQ(disarms, 1);
}

// ---- 2. a new connection inherits nothing -------------------------------------------------------------

TEST(a_reopened_channel_does_not_drive_on) {
    Bench b; b.active();
    b.at(1100); b.fail = EIO; b.good(GUIDED); b.tick();
    CHECK(!b.c.transport.is_open());
    b.fail = 0; b.got.clear(); b.reopen();
    b.at(1150); b.tick(); b.at(1200); b.cmd(0.5f, 3); b.tick();
    CHECK_EQ(b.moving(), 0); CHECK(b.t.drive() == Drive::IDLE); CHECK(b.t.link() == Link::DOWN);
    CHECK_EQ(b.cmds(176, float(HOLD)), 1);                         // at once, heard or not
    // the autopilot is still in GUIDED: driving needs a new engage, and that needs the HOLD
    b.at(1250); b.good(GUIDED); b.att(); b.pos(); b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK(b.t.engage(b.now) != Refuse::OK);
    b.at(1300); b.good(HOLD); b.cmd(0.5f, 4); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0);
    CHECK(b.t.engage(b.now) == Refuse::OK);
}

TEST(a_connection_replaced_within_one_tick_is_noticed) {
    Bench b; b.active(); b.got.clear();
    b.reopen();                                                    // closed and opened between two ticks: nobody saw it closed
    b.at(1100); b.cmd(0.5f, 2); b.tick();
    CHECK_EQ(b.moving(), 0); CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
}

TEST(bytes_requests_and_samples_of_the_old_connection_are_gone) {
    Bench b; b.up();
    {   // half a frame and a whole one of the old connection are still unread
        uint8_t f[mav::kMaxFrame]; mav::Statustext s; for (size_t i = 0; i < 50; ++i) s.text[i] = 'x';
        mav::encode_msg(1, 1, 0, s, f); b.batch.assign(f, f + 10); b.batching = true; b.deposit(); b.batching = false; }
    b.at(1010); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::OK);  // unanswered when the channel goes
    b.tick(); const uint64_t old = b.c.transport.connection();
    b.batching = true; b.hb(HOLD, true); b.c.received(old, b.now, b.batch.data(), b.batch.size()); b.batch.clear(); b.batching = false;
    b.got.clear(); b.reopen();
    b.at(1100); b.tick(); CHECK(b.t.link() == Link::DOWN);         // the old heartbeat does not count
    b.at(1110); b.hb(HOLD, true);                                  // read at once: no residue in the parser
    CHECK(b.t.link() != Link::DOWN);
    b.at(1120); b.att(); b.tick(); CHECK(b.t.link() == Link::UP);
    CHECK(b.t.engage(b.now) == Refuse::STALE_DATA);                // RC and EKF were the old connection's
    b.ekf(); CHECK(b.t.engage(b.now) == Refuse::STALE_DATA);
    b.rc(); CHECK(b.t.engage(b.now) == Refuse::OK);
    CHECK_EQ(b.cmds(176, float(MANUAL)), 0);
}

TEST(reports_heard_while_the_link_was_down_do_not_count) {
    Bench b; b.up();
    b.at(6100); b.tick(); CHECK(b.t.link() == Link::DOWN);
    b.at(6200); b.rc(); b.ekf(); b.at(6300); b.hb(HOLD, true); b.at(6301); b.att(); b.at(6310); b.tick();
    CHECK(b.t.link() == Link::UP);
    CHECK(b.t.engage(b.now) == Refuse::STALE_DATA);
}

TEST(an_unconfirmed_estop_goes_out_on_the_new_connection) {
    Bench b; b.active(); b.at(1100); b.blocked = true; b.t.estop(b.now); b.tick();
    b.fail = EIO; b.at(1110); b.tick(); b.fail = 0; b.blocked = false; b.got.clear(); b.reopen();
    b.at(1120); b.hb(GUIDED, true); b.tick();
    CHECK(b.got.size() >= 2 && b.cmds(400, 21196.0f) == 1 && b.cmds(176, float(HOLD)) == 1);
    CHECK(b.t.drive() == Drive::ESTOP);
}

TEST(a_hold_that_was_not_answered_is_asked_again_on_the_new_connection) {
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick();
    b.at(1070); b.fail = EIO; b.t.disarm(b.now); b.tick(); b.fail = 0; b.reopen(); b.got.clear();
    b.at(1100); b.tick(); b.hb(GUIDED, true); b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(400), 1);
    // the same if someone had asked for that HOLD, too
    Bench c; c.active(); c.at(1060); c.t.disengage(c.now); c.tick();
    c.at(1070); c.fail = EIO; CHECK(c.t.set_mode(HOLD, c.now) == Refuse::OK); c.tick(); c.fail = 0; c.reopen(); c.got.clear();
    c.at(1100); c.tick(); c.hb(GUIDED, true); c.tick();
    CHECK_EQ(c.cmds(176, float(HOLD)), 1);
}

// ---- 3. disarm, takeover, handshake ---------------------------------------------------------------------

TEST(disarm_ends_driving_at_once) {
    for (int result : {0, 4, -1}) {                                // accepted, denied, unanswered
        Bench b; b.active();
        b.at(1060); CHECK(b.t.disarm(b.now) == Refuse::OK); b.tick();
        CHECK(b.t.drive() == Drive::IDLE);
        b.at(1070); if (result >= 0) b.ack(400, uint8_t(result));
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK_EQ(b.moving(), 0); CHECK(!b.sps().empty());
        CHECK_EQ(b.cmds(400, 0), 1); CHECK(b.cmds(176, float(HOLD)) >= 1);      // a refused disarm does not leave it in GUIDED
        CHECK(b.t.engage(b.now) != Refuse::OK);
    }
}

TEST(disarm_during_the_handshake_cancels_it) {
    Bench b; b.engaging();
    b.at(1020); b.ack(176); b.at(1030); b.t.disarm(b.now); b.tick();
    b.at(1040); b.hb(GUIDED, true); b.at(1050); b.tick(); b.at(1060); b.cmd(0.5f, 2); b.at(1100); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.count(Ev::ENGAGED), 0);
}

TEST(a_disarm_stands_until_it_is_shown) {
    Bench b; b.up(); b.at(1010); b.t.disarm(b.now); b.tick();
    CHECK(b.t.engage(b.now) == Refuse::STOPPING);
    b.at(1020); b.ack(400); CHECK(b.t.engage(b.now) == Refuse::STOPPING);
    b.at(1100); b.hb(HOLD, true); b.tick();                        // that ACK was not its, it is still armed: again
    CHECK(b.t.engage(b.now) == Refuse::STOPPING); CHECK(b.t.arm(b.now) == Refuse::STOPPING); CHECK_EQ(b.cmds(400, 0), 2);
    b.at(1200); b.hb(HOLD, false); CHECK(b.t.engage(b.now) == Refuse::NOT_ARMED); CHECK(b.t.arm(b.now) == Refuse::OK);
}

TEST(engage_after_our_own_mode_change_needs_a_heartbeat_that_shows_hold) {
    Bench b; b.up(); b.at(1010); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::OK); b.tick(); b.at(1020); b.ack(176);
    CHECK(b.t.engage(b.now) == Refuse::MODE);                      // the last heartbeat still said HOLD
    b.at(1100); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::OK);
}

TEST(conditions_are_checked_again_when_a_request_leaves) {
    {   Bench b; b.up(false); b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK);
        b.at(1011); b.rc(1800); b.at(1012); b.hb(MANUAL, false); b.at(1020); b.tick(); b.at(1600); b.tick();
        int arms = 0; for (auto& g : b.got) arms += g.cmd == 400; CHECK_EQ(arms, 0); }
    {   Bench b; b.up(false); b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK);
        b.at(1011); b.rc(1800); b.at(1020); b.tick(); CHECK_EQ(b.cmds(400), 0); }
    {   Bench b; b.up(); b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK);
        b.at(1011); b.hb(MANUAL, false); b.at(1020); b.tick();
        CHECK_EQ(b.cmds(176, float(GUIDED)), 0); CHECK(b.t.drive() == Drive::YIELDED); }
    {   Bench b; b.up(); b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK);
        b.at(1011); b.ekf(0x1); b.at(1020); b.tick();
        CHECK_EQ(b.cmds(176, float(GUIDED)), 0); CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1); }
    {   Bench b; b.up(false); b.blocked = true;                    // the same while it waits for the channel
        b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK); b.tick(); b.at(1020); b.rc(1800); b.tick();
        b.blocked = false; b.at(1030); b.tick(); CHECK_EQ(b.cmds(400), 0); }
    {   Bench b; b.up(false); b.blocked = true;                    // and an old one does not leave late
        b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK); b.tick();
        for (; b.now < 2010; b.now += 10) { if (b.now % 50 == 0) b.good(HOLD, false); b.tick(); }
        b.blocked = false; b.tick(); CHECK_EQ(b.cmds(400), 0); CHECK_EQ(b.count(Ev::WITHDRAWN), 1);
        CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 0); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::BUSY)); }   // "not sent", not "unanswered"
}

TEST(conditions_are_checked_again_at_activation) {
    Bench b; b.engaging();
    b.at(1020); b.ack(176); b.ekf(0x1); b.hb(GUIDED, true); b.tick();
    CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::ENGAGED), 0); CHECK_EQ(b.count(Ev::ENGAGE_FAILED), 1);
    CHECK_EQ(b.cmds(176, float(HOLD)), 1);                         // it is in GUIDED because of us
}

TEST(a_takeover_counts_even_if_it_is_over_in_the_same_batch) {
    {   Bench b; b.active(); b.at(1090); b.batching = true; b.rc(1800); b.rc(1500); b.batching = false; b.deposit();
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_STICKS), 1); CHECK_EQ(b.moving(), 0); }
    {   Bench b; b.active(); b.at(1090); b.batching = true; b.hb(MANUAL, true); b.hb(GUIDED, true); b.batching = false; b.deposit();
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_MODE), 1); CHECK_EQ(b.moving(), 0); }
    {   Bench b; b.active(); b.at(1090); b.batching = true; b.hb(GUIDED, false); b.hb(GUIDED, true); b.batching = false; b.deposit();
        b.at(1100); b.cmd(0.5f, 2); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_DISARMED), 1); CHECK_EQ(b.moving(), 0); }
}

TEST(a_takeover_during_the_handshake_ends_it) {
    {   Bench b; b.engaging(); b.at(1015); b.hb(MANUAL, true); b.at(1020); b.tick();
        b.at(1030); b.ack(176); b.at(2000); b.good(GUIDED); b.cmd(0.5f, 2); b.tick(); b.at(2050); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::YIELD_MODE), 1); CHECK_EQ(b.moving(), 0);
        CHECK_EQ(b.cmds(176, float(HOLD)), 1); }                   // GUIDED came through after all: it was ours, it ends
    {   Bench b; b.engaging(); b.at(1015); b.rc(1800); b.rc(1500); b.tick(); b.at(1020); b.ack(176); b.hb(GUIDED, true); b.tick();
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::ENGAGED), 0); }
    {   Bench b; b.engaging(); b.at(1015); b.batching = true; b.ack(176); b.hb(GUIDED, true); b.hb(HOLD, true); b.hb(GUIDED, true);
        b.batching = false; b.deposit(); b.at(1020); b.tick();      // GUIDED, left again, GUIDED: not one unbroken grant
        CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.count(Ev::ENGAGED), 0); }
}

TEST(only_release_ends_a_yield) {
    Bench b; b.active(); b.at(1060); b.rc(1800); b.tick(); CHECK(b.t.drive() == Drive::YIELDED);
    b.at(1070); b.rc(); b.hb(HOLD, true);
    b.t.disengage(b.now); CHECK(b.t.drive() == Drive::YIELDED);
    CHECK(b.t.set_mode(HOLD, b.now) == Refuse::OK); CHECK(b.t.drive() == Drive::YIELDED);
    b.t.disarm(b.now); CHECK(b.t.drive() == Drive::YIELDED);
    b.at(1080); b.hb(HOLD, false); b.at(1090); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::BUSY);
    CHECK(b.t.release(b.now) == Refuse::OK); CHECK(b.t.engage(b.now) == Refuse::OK);
    Bench d; d.active(); d.at(1060); d.rc(1800); d.tick(); d.reopen(); d.at(1070); d.tick();
    CHECK(d.t.drive() == Drive::YIELDED);                          // nor does a new connection
}

TEST(the_zeros_after_a_stop_do_not_depend_on_commands) {
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick(); b.cmd(0.5f, 2);    // the publisher's last one
    b.got.clear();
    for (; b.now < 4000;) { b.at(b.now + 10); if (b.now % 50 == 0) b.good(GUIDED); b.tick(); }
    CHECK(b.sps().size() >= 8); CHECK_EQ(b.moving(), 0);
    CHECK(check::last(b.sps()).ms < 1060 + 500);                         // unanswered: no more of them, the controller's own limit must act
    // and none once HOLD is shown, though the disarm of the e-stop still stands
    Bench c; c.active(); c.at(1060); c.t.estop(c.now); c.at(1070); c.hb(HOLD, true); const size_t n = c.sps().size();
    for (; c.now < 1500;) { c.at(c.now + 10); if (c.now % 50 == 0) c.good(HOLD); c.tick(); }
    CHECK_EQ(c.t.health(c.now).stops, 3u); CHECK_EQ(c.sps().size(), n);
}

// ---- 4. deadlines before new data -------------------------------------------------------------------------

TEST(a_command_gap_of_300_ms_is_a_stop) {
    for (uint64_t gap : {uint64_t(290), uint64_t(299), uint64_t(300), uint64_t(301), uint64_t(450), uint64_t(1005)}) {
        Bench b; b.active();                                       // the last command is of 1020
        for (uint64_t s = 1060; s < 1020 + gap; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
        b.at(1020 + gap); b.cmd(0.5f, 2);                          // it comes before the tick that would have noticed
        const size_t n = b.sps().size();
        for (int i = 0; i < 20; ++i) { b.at(b.now + 10); if (i % 5 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(b.now)); } b.tick(); }
        if (gap < 300) { CHECK(b.t.drive() == Drive::ACTIVE); CHECK(b.moving(n) > 0); }
        else {
            CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::CMD_HOLD), 1); CHECK_EQ(b.moving(n), 0);
            CHECK(b.cmds(176, float(HOLD)) >= 1); CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
        }
    }
}

TEST(a_paused_connector_does_not_drive_on) {
    for (uint64_t pause : {uint64_t(310), uint64_t(1200), uint64_t(6040)}) {
        Bench b; b.active(); b.at(1060); b.tick(); b.got.clear();
        // the process stood still; then everything that piled up is handled before the next tick
        b.at(1060 + pause); b.good(GUIDED); b.cmd(0.5f, 2); b.tick();
        for (int i = 0; i < 20; ++i) { b.at(b.now + 10); if (i % 5 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(b.now)); } b.tick(); }
        CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK(b.cmds(176, float(HOLD)) >= 1);
    }
}

TEST(a_pause_counts_although_commands_seem_to_flow) {
    Bench b; b.active(); b.at(1060); b.tick(); b.got.clear();
    for (uint64_t s = 1100; s <= 1500; s += 50) { b.at(s); b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); }   // no tick for 440 ms
    b.tick(); CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0);
}

TEST(one_pause_is_one_break_of_the_link) {
    // the control thread stands still while driving; the reader goes on, a chunk every 50 ms, each with its time
    for (uint64_t pause : {uint64_t(1900), uint64_t(2500), uint64_t(3700), uint64_t(4990), uint64_t(5300), uint64_t(8000)}) for (uint64_t phase = 0; phase < 1000; phase += 150) {
        Bench b; b.active(); b.evs.clear(); b.got.clear(); bool early = false;
        b.on_event = [&](const Event& e) { if (e.kind != Ev::LINK_UP && b.t.link() != Link::UP) early |= b.t.engage(b.now) == Refuse::OK || b.t.arm(b.now) == Refuse::OK; };
        auto chunk = [&](uint64_t s) { b.at(s); if ((s + phase) / 50 * 50 % 1000 == 0) b.hb(GUIDED, true); b.rc(); b.ekf(); b.att(); b.pos(); };
        const uint64_t end = 1050 + pause;
        b.batching = true; for (uint64_t s = 1100; s < end; s += 50) { chunk(s); b.deposit(); } b.batching = false;
        b.at(end); b.tick();
        CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK(b.t.health(b.now).stops == 2u); CHECK(b.t.link() != Link::UP);
        for (uint64_t s = end / 50 * 50 + 50; s < end + 2500; s += 10) { if (s % 50 == 0) chunk(s); else b.at(s); b.tick(); }
        CHECK_EQ(b.count(Ev::LINK_STALE), 1); CHECK_EQ(b.count(Ev::LINK_SYNC), 1); CHECK_EQ(b.count(Ev::LINK_UP), 1); CHECK(b.count(Ev::LINK_DOWN) <= 1);
        CHECK(b.t.link() == Link::UP); CHECK(!early); CHECK_EQ(b.t.health(b.now).stops, 2u); CHECK(b.cmds(176, float(HOLD)) >= 2);
    }
}

TEST(an_old_heartbeat_does_not_open_the_link) {
    for (bool down : {false, true}) {
        Bench b; b.up(); const uint64_t t = down ? 7000 : 3000; b.at(t); b.tick(); CHECK(b.t.link() == (down ? Link::DOWN : Link::STALE)); b.evs.clear();
        b.batching = true; b.at(t - 1000); b.good(HOLD); b.att(uint32_t(t - 1000)); b.deposit(); b.batching = false; b.at(t); b.tick();
        CHECK_EQ(b.count(Ev::LINK_SYNC), 0); CHECK(b.t.engage(b.now) == Refuse::LINK);
        if (down) { CHECK(!b.t.state().have_rc); CHECK(!b.t.state().have_ekf); }               // what came while DOWN does not count
        b.at(t + 10); b.hb(HOLD, true); b.tick(); CHECK_EQ(b.count(Ev::LINK_SYNC), 1); CHECK(b.t.link() == Link::SYNC);
    }
    // old by the clock of now, not by that of the last thing handled: nothing had moved our time since 7000
    Bench e; e.up(); e.at(7000); e.tick(); e.evs.clear();
    e.batching = true; e.at(8000); e.hb(HOLD, true); e.deposit(); e.batching = false; e.at(12000); e.tick();
    CHECK_EQ(e.count(Ev::LINK_SYNC), 0); CHECK_EQ(e.count(Ev::LINK_STALE), 0); CHECK(e.t.link() == Link::DOWN);
    // but what it says counts: a passenger who has taken over
    Bench c; c.active(); c.at(1060); c.t.disengage(c.now); c.batching = true; c.at(1100); c.hb(MANUAL, true); c.deposit(); c.batching = false;
    c.at(4000); c.tick(); CHECK_EQ(c.t.health(c.now).stops, 0u);
}

TEST(data_carries_the_time_it_was_read) {
    Bench b; b.active();
    // the reader thread goes on while the control thread stands: 1060 ms old reports are not fresh ones
    b.at(1100); b.batching = true; b.rc(); b.ekf(); b.batching = false; b.deposit();
    b.at(2700); b.batching = true; b.hb(HOLD, true); b.att(); b.batching = false; b.deposit();
    b.tick();
    CHECK(b.t.drive() == Drive::IDLE);
    CHECK_EQ(b.t.state().rc_ms, uint64_t(1100)); CHECK_EQ(b.t.state().ekf_ms, uint64_t(1100));
    CHECK(!b.t.rc_fresh()); CHECK(b.t.engage(b.now) != Refuse::OK);
}

TEST(a_link_gap_is_noticed_although_the_link_is_back) {
    Bench b; b.active(); b.at(1060); b.tick();
    b.at(7100); b.good(GUIDED); b.tick();
    CHECK_EQ(b.count(Ev::LINK_STALE), 1); CHECK_EQ(b.count(Ev::LINK_DOWN), 1); CHECK(b.t.drive() == Drive::IDLE);
}

// ---- 5. one writer decides at the moment of writing (the second review's traces) -----------------------------

namespace {
// what the autopilot must not get: motion whose command is 300 ms old
int too_old(const Bench& b) { int k = 0; for (auto& g : b.got) k += g.id == 84 && (g.vx != 0 || g.w != 0) && g.ms - g.date >= 300; return k; }
std::string order(const Bench& b, size_t from = 0) {               // F D H Z M(otion) A(rm) h(eartbeat) i(nterval) .
    std::string s;
    for (size_t i = from; i < b.got.size(); ++i) {
        const Got& g = b.got[i];
        s += is_disarm(g, true) ? 'F' : is_disarm(g, false) ? 'D' : is_hold(g) ? 'H' : g.cmd == 400 ? 'A' : g.cmd == 511 ? 'i'
             : g.id == 84 ? (g.vx != 0 || g.w != 0 ? 'M' : 'Z') : g.id == 0 ? 'h' : '.';
    }
    return s;
}
bool starts(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }
}  // namespace

TEST(a_pause_inside_a_tick_does_not_let_old_motion_out) {
    for (int where = 0; where < 3; ++where) for (uint64_t pause : {uint64_t(10), uint64_t(60), uint64_t(370)}) {
        Bench b; b.active();                                       // the command is of 1020
        for (uint64_t s = 1060; s <= 1270; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
        b.got.clear(); b.at(1310); bool once = false;
        auto stall = [&] { if (!once) { once = true; b.now += pause; } };
        if (where == 0) { b.on_event = [&](const Event&) { stall(); }; b.batching = true; b.ack(511, 2); b.batching = false; b.deposit(); }     // a handler
        if (where == 1) { b.on_write = stall; b.t.disarm(0); }     // the write before
        if (where == 2) b.blocked = true, b.tick(), b.now += pause, b.blocked = false;        // the channel
        b.tick(); b.tick();
        CHECK_EQ(too_old(b), 0);
        if (pause == 370) { CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.moving(), 0); CHECK(b.cmds(176, float(HOLD)) >= 1); }
    }
    // the write of the heartbeat takes long, and the setpoint is next
    Bench b; b.active();
    for (uint64_t s = 1060; s < 2000; s += 10) { b.at(s); if (s % 50 == 0) { b.good(GUIDED); if (s <= 1850) b.cmd(0.5f, uint32_t(s)); } b.tick(); }
    b.got.clear(); b.at(2000); bool once = false; b.on_write = [&] { if (!once) { once = true; b.now += 200; } };
    b.tick(); CHECK(starts(order(b), "hHZ")); CHECK_EQ(b.moving(), 0);
}

TEST(half_a_setpoint_is_judged_again_after_every_piece) {
    Bench b; b.active(); b.at(1100); b.cmd(0.5f, 2);
    b.on_write = [&] { if (b.short_left < 0) b.short_left = 30; };  // 30 bytes, and then time passes
    b.tick(); b.on_write = nullptr; b.short_left = -1; const size_t n = b.sps().size();
    b.at(1199); b.tick(); CHECK_EQ(int(b.sps().size()), int(n) + 2);        // still right, and the next one
    Bench d; d.active(); d.at(1100); d.cmd(0.5f, 2); d.short_left = 30; d.tick(); d.short_left = -1; d.got.clear();
    d.at(1200); d.cmd(0.5f, 3); d.tick(); CHECK_EQ(d.moving(), 1); CHECK_EQ(check::nth(d.sps(), 0).date, 1200u);
    CHECK_EQ(d.t.health(d.now).withdrawn, uint64_t(1));
}

TEST(a_pause_in_the_ticks_own_callback_counts) {
    // one stream, whose requests stay unanswered: the tick that says so has a setpoint to send, and nothing before it
    Config k; k.hz_local_pos = k.hz_global_pos = k.hz_gps = k.hz_ekf = k.hz_sys = k.hz_battery = k.hz_rc = k.hz_servo = 0;
    Bench b(k); b.active(); bool once = false;
    b.on_event = [&](const Event& e) { if (e.kind == Ev::ACK_TIMEOUT && !once) { once = true; b.got.clear(); b.now += 370; } };
    for (uint64_t s = 1100; !once && s < 9000; s += 50) { b.at(s); b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); b.tick(); }
    CHECK(once); CHECK_EQ(b.moving(), 0); CHECK_EQ(too_old(b), 0); CHECK(b.t.drive() == Drive::IDLE);
}

TEST(half_a_setpoint_is_no_younger_for_a_newer_command) {
    Bench b; b.active();                                           // the command is of 1020
    for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); if (s < 1300) b.tick(); }
    b.got.clear(); b.short_left = 30; b.tick(); b.short_left = 0;  // begun when the command was 280 ms old
    b.at(1310); b.cmd(0.5f, 2); b.at(1325); b.short_left = -1; b.tick();
    CHECK(b.t.drive() == Drive::ACTIVE); CHECK_EQ(too_old(b), 0); CHECK_EQ(b.moving(), 0);
    b.at(1350); b.tick(); CHECK_EQ(b.moving(), 1); CHECK_EQ(check::last(b.sps()).date, 1310u);
}

TEST(a_stop_does_not_wait_for_what_is_unread) {
    Bench b; b.active(); b.got.clear(); b.at(1060);
    b.batching = true; b.good(GUIDED); b.batching = false; b.deposit();
    b.t.estop(b.now); CHECK(starts(order(b), "FHZ"));
}

TEST(a_report_read_while_the_stop_was_being_written_is_no_proof) {
    Bench b; b.up(); b.at(1060); bool once = false;
    b.on_write = [&] { if (once) return; once = true; b.now = 1070; b.batching = true; b.hb(HOLD, false); b.batching = false; b.deposit(); b.now = 1080; };
    CHECK(b.t.disarm(b.now) == Refuse::OK); CHECK(once); b.tick();
    CHECK_EQ(b.t.health(b.now).stops, 4u);
    b.at(1100); b.hb(HOLD, false); CHECK_EQ(b.t.health(b.now).stops, 0u);
}

TEST(a_heartbeat_does_not_carry_an_arm_past_a_takeover) {
    for (uint64_t open = 1960; open <= 2010; ++open) {
        Bench b; b.up(false);
        for (uint64_t s = 1010; s <= 1940; s += 10) { b.at(s); if (s % 50 == 0) b.good(HOLD, false); b.tick(); }
        b.at(1950); b.good(HOLD, false); b.blocked = true; CHECK(b.t.arm(b.now) == Refuse::OK); b.tick();
        b.at(1960); b.rc(1800); b.got.clear(); b.blocked = false; b.at(open); b.tick(); b.at(open + 10); b.tick();
        CHECK(order(b).find('A') == std::string::npos); CHECK_EQ(b.count(Ev::WITHDRAWN), 1); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::STICKS));
    }
}

TEST(a_takeover_that_arrives_during_a_tick_comes_first) {
    bool once = false;
    Bench c; c.active();
    for (uint64_t s = 1060; s < 2000; s += 10) { c.at(s); if (s % 50 == 0) { c.good(GUIDED); c.cmd(0.5f, uint32_t(s)); } c.tick(); }
    c.got.clear(); c.at(2000); c.good(GUIDED); c.cmd(0.5f, 2000);
    c.on_write = [&] { if (!once) { once = true; c.batching = true; c.rc(1800); c.batching = false; c.deposit(); } };        // while the heartbeat is written
    c.tick();
    CHECK(c.t.drive() == Drive::YIELDED); CHECK_EQ(c.moving(), 0); CHECK(starts(order(c), "hHZ"));
}

// ---- 6. a stop is a state (the second review's traces) ------------------------------------------------------

TEST(nothing_weaker_replaces_an_estop) {
    using Act = void (*)(Bench&);
    for (Act a : {Act([](Bench& b) { b.t.disarm(b.now); }), Act([](Bench& b) { b.t.estop(b.now); }), Act([](Bench& b) { b.t.set_mode(HOLD, b.now); }),
                  Act([](Bench& b) { b.t.disengage(b.now); }), Act([](Bench& b) { CHECK(b.t.release(b.now) == Refuse::ESTOP); })}) {
        for (long part : {-1L, 1L, 20L, 43L}) {
            Bench b; b.active(); b.got.clear();
            if (part < 0) b.blocked = true; else b.short_left = part;
            b.at(1060); b.t.estop(b.now); b.at(1070); a(b);
            b.blocked = false; b.short_left = -1; b.at(1080); b.tick();
            CHECK(starts(order(b), "FHZ")); CHECK_EQ(b.t.health(b.now).stops, 3u);
        }
    }
}

TEST(half_a_hold_is_still_right_when_an_estop_comes) {
    for (long cut : {1L, 20L, 43L}) {
        Bench b; b.active(); b.got.clear(); b.at(1060); b.short_left = cut; b.t.disengage(b.now);
        b.at(1070); b.t.estop(b.now); b.short_left = -1; b.at(1080); b.tick();
        CHECK(starts(order(b), "HFZ")); CHECK_EQ(b.rx.stats().crc_errors, uint64_t(0));
        b.at(1100); b.hb(HOLD, false); CHECK(b.t.estop_confirmed());
        // half an ordinary disarm is not: the forced one replaces it
        Bench c; c.up(); c.got.clear(); c.at(1060); c.short_left = cut; c.t.disarm(c.now);
        c.at(1070); c.t.estop(c.now); c.short_left = -1; c.at(1080); c.tick();
        CHECK(starts(order(c), "FHZ")); CHECK_EQ(c.rx.stats().crc_errors, uint64_t(1));
    }
}

TEST(on_a_narrow_channel_every_stop_makes_progress) {
    Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1060); b.t.estop(b.now);
    for (uint64_t s = 1070; s <= 6060; s += 10) {
        b.at(s); if (s % 50 == 0) b.good(GUIDED);
        if (s >= 1560 && (s - 1560) % 500 == 0) { b.blocked = false; b.short_left = 44; }      // one command's worth
        b.tick();
    }
    const std::string o = order(b); const int f = int(std::count(o.begin(), o.end(), 'F')), h = int(std::count(o.begin(), o.end(), 'H'));
    CHECK(starts(o, "FH")); CHECK(f >= 4 && h >= 4); CHECK(std::abs(f - h) <= 1);
}

TEST(a_stop_goes_before_whatever_else_is_due) {
    Bench b; b.active(); b.drive_blocked(1990);
    b.got.clear(); b.at(2000); b.good(GUIDED); b.blocked = false; b.short_left = 21;           // the heartbeat would just fit
    b.t.estop(b.now); b.short_left = -1; b.tick();
    CHECK(starts(order(b), "FHZh"));
}

TEST(a_stop_that_the_channel_refuses_is_tried_again) {
    Bench b; b.active(); b.got.clear();
    b.at(1060); b.fail = EMSGSIZE; b.t.estop(b.now);
    b.fail = 0; b.tick(); CHECK_EQ(b.moving(), 0);
    for (uint64_t s = 1070; s <= 1160; s += 10) { b.at(s); b.tick(); }
    CHECK_EQ(b.cmds(400, 21196.0f), 1); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
}

TEST(a_stop_does_not_need_to_hear_the_autopilot) {
    Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1060); b.t.estop(b.now);
    for (uint64_t s = 1070; s <= 6090; s += 10) { b.at(s); b.tick(); }                         // nothing comes in, nothing goes out
    CHECK(b.t.link() == Link::DOWN); CHECK_EQ(b.t.health(b.now).stops, 3u);
    b.blocked = false; b.at(6100); b.tick(); CHECK(starts(order(b), "FHZ"));
    for (auto& g : b.got) if (g.cmd) { CHECK_EQ(g.sys, 1); CHECK_EQ(g.comp, 1); }
    b.got.clear(); for (uint64_t s = 6110; s <= 16100; s += 10) { b.at(s); b.tick(); }
    CHECK_EQ(b.cmds(400, 21196.0f), 10);                           // it left at 6100, and into silence for 10 s: see below
    CHECK(b.t.health(b.now).stop_tries >= 10); CHECK_EQ(b.t.health(b.now).stop_age_ms, uint64_t(16100 - 1060)); CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 2);
}

TEST(a_stop_is_not_sent_into_silence_for_ever) {
    // disengaged while the passenger can take over; nothing is heard any more
    for (bool reopen : {false, true}) {
        Bench b; b.active(); b.got.clear(); b.at(1060); b.t.disengage(b.now); std::vector<uint64_t> at;
        for (uint64_t s = 1070; s <= 40000; s += 10) { b.at(s); if (reopen && s % 3000 == 0) b.reopen(); b.tick(); }
        uint64_t last = 0; for (auto& g : b.got) if (is_hold(g)) last = g.ms;
        CHECK(last >= 10000 && last < 11050); if (!reopen) CHECK_EQ(b.cmds(176, float(HOLD)), 11);       // 10 s after the last heartbeat (1050)
        // it stands all the same
        CHECK_EQ(b.t.health(b.now).stops, 2u); CHECK(b.t.health(b.now).stop_age_ms > 38000);
        CHECK(b.t.arm(b.now) != Refuse::OK); CHECK(b.t.engage(b.now) != Refuse::OK);
        // telemetry alone proves nothing and starts nothing; a heartbeat that shows GUIDED does
        b.got.clear(); b.at(40010); b.ack(511); b.tick(); CHECK_EQ(b.cmds(176, float(HOLD)), 0);
        b.at(40020); b.hb(GUIDED, true); b.tick(); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
        b.at(40030); b.good(HOLD); b.att(); b.tick(); CHECK_EQ(b.t.health(b.now).stops, 0u); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
    }
    // other frames are no heartbeat: the mode is as unknown as before
    Bench e; e.active(); e.got.clear(); e.at(1060); e.t.disengage(e.now);
    for (uint64_t s = 1070; s <= 20000; s += 10) { e.at(s); if (s % 50 == 0) e.rc(); e.tick(); }
    CHECK_EQ(e.cmds(176, float(HOLD)), 11);
    // and one that shows MANUAL ends it: the passenger is not disturbed
    Bench c; c.active(); c.at(1060); c.t.disengage(c.now); for (uint64_t s = 1070; s <= 20000; s += 10) { c.at(s); c.tick(); }
    c.got.clear(); c.at(20010); c.hb(MANUAL, true); c.tick(); CHECK_EQ(c.cmds(176), 0); CHECK_EQ(c.t.health(c.now).stops, 0u);
}

TEST(an_estop_that_never_left_is_not_given_up) {
    Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1060); b.t.estop(b.now);
    for (uint64_t s = 1070; s <= 30000; s += 10) { b.at(s); b.tick(); }
    b.blocked = false;
    for (uint64_t s = 30010; s <= 60000; s += 10) { b.at(s); b.tick(); }
    CHECK_EQ(b.cmds(400, 21196.0f), 11); CHECK_EQ(b.cmds(176, float(HOLD)), 0);                // the disarm for 10 s; HOLD adds nothing by now
    b.got.clear(); b.at(60010); b.hb(GUIDED, true); b.tick(); CHECK_EQ(b.cmds(400, 21196.0f), 1); CHECK_EQ(b.cmds(176, float(HOLD)), 1);      // both when it is heard again
}

TEST(a_person_in_manual_answers_a_hold_but_no_forced_disarm) {
    // the connector's HOLD, answered or still waiting for the channel, and the passenger takes the stick
    for (bool blocked : {false, true}) {
        Bench b; b.active(); b.got.clear(); b.blocked = blocked; b.at(1060); b.t.disengage(b.now); b.at(1100); b.hb(MANUAL, true); b.tick();
        b.blocked = false; CHECK_EQ(b.t.health(b.now).stops, 0u);
        for (uint64_t s = 1110; s <= 4000; s += 10) { b.at(s); if (s % 50 == 0) b.good(MANUAL); b.tick(); }
        CHECK_EQ(b.cmds(176, float(HOLD)), blocked ? 0 : 1);
    }
    // e-stop: HOLD ends, the disarm goes on, over a new connection too, until the chair is disarmed
    Bench b; b.active(); b.got.clear(); b.at(1060); b.t.estop(b.now); b.at(1100); b.hb(MANUAL, true);
    for (uint64_t s = 1110; s <= 4000; s += 10) { b.at(s); if (s == 2500) b.reopen(); if (s % 50 == 0 && s != 2500) b.good(MANUAL); b.tick(); }
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK(b.cmds(400, 21196.0f) >= 4); CHECK(!b.t.estop_confirmed()); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    // not even if the disarm was accepted
    b.at(4010); b.ack(400); b.at(4050); b.hb(MANUAL, true); b.tick(); CHECK(b.t.health(b.now).stops & 1u); CHECK(!b.t.estop_confirmed());
    // back in GUIDED it is nobody's choice any more
    b.got.clear(); b.at(4100); b.hb(GUIDED, true); b.tick(); CHECK(b.cmds(176, float(HOLD)) == 1);
    b.at(4200); b.hb(MANUAL, false); CHECK(b.t.estop_confirmed());
}

TEST(a_person_in_manual_answers_an_ordinary_disarm) {
    auto manual = [](Bench& b, uint64_t end) { for (uint64_t s = b.now + 10; s <= end; s += 10) { b.at(s); if (s % 50 == 0) b.good(MANUAL); b.tick(); } };
    for (int answer : {-1, 0, 4}) {                                // lost, accepted (and armed again), refused
        Bench b; b.up(); b.at(1100); b.hb(MANUAL, true); b.tick(); b.got.clear(); b.evs.clear();
        b.at(1110); CHECK(b.t.disarm(b.now) == Refuse::OK); b.tick(); if (answer >= 0) { b.at(1120); b.ack(400, uint8_t(answer)); }
        manual(b, 6000);
        CHECK_EQ(b.cmds(400, 0), 1); CHECK_EQ(b.t.health(b.now).stops, 0u);
        int said = 0; for (auto& e : b.evs) said += e.kind == Ev::ACK_TIMEOUT && e.code == 400; CHECK_EQ(said, 1);
    }
    // asked for in GUIDED, and the passenger takes over: nothing more, or nothing at all if it has not left yet
    for (bool blocked : {false, true}) {
        Bench b; b.active(); b.got.clear(); b.blocked = blocked; b.at(1060); b.t.disarm(b.now); b.at(1100); b.hb(MANUAL, true); b.tick(); b.blocked = false;
        manual(b, 6000); CHECK_EQ(b.cmds(400, 0), blocked ? 0 : 1); CHECK_EQ(b.cmds(176), blocked ? 0 : 1); CHECK_EQ(b.t.health(b.now).stops, 0u);
    }
    // asked for in MANUAL while the channel is full: a report of before it left is no answer, so it does leave
    Bench c; c.up(); c.at(1100); c.hb(MANUAL, true); c.tick(); c.got.clear(); c.blocked = true; c.at(1110); c.t.disarm(c.now); manual(c, 1400);
    CHECK_EQ(c.t.health(c.now).stops, 4u); c.blocked = false; manual(c, 6000); CHECK_EQ(c.cmds(400, 0), 1);
    // done: no complaint. And in any other mode it goes on
    Bench d; d.up(); d.at(1010); d.t.disarm(d.now); d.at(1100); d.hb(MANUAL, false); CHECK_EQ(d.t.health(d.now).stops, 0u); CHECK_EQ(d.count(Ev::ACK_TIMEOUT), 0);
    Bench e; e.up(); e.got.clear(); e.at(1010); e.t.disarm(e.now); for (uint64_t s = 1020; s <= 4000; s += 10) { e.at(s); if (s % 50 == 0) e.good(HOLD); e.tick(); }
    CHECK(e.cmds(400, 0) >= 4);
}

TEST(a_hold_asked_for_in_manual_is_not_answered_by_that_manual) {
    auto ask = [](Bench& b) { b.up(); b.at(1100); b.hb(MANUAL, true); b.tick(); b.got.clear(); b.at(1110); CHECK(b.t.set_mode(HOLD, b.now) == Refuse::OK); b.tick(); };
    Bench b; ask(b);                                               // lost: asked again
    for (uint64_t s = 1120; s <= 2200; s += 10) { b.at(s); if (s % 50 == 0) b.good(MANUAL); b.tick(); }
    CHECK_EQ(b.cmds(176, float(HOLD)), 3); CHECK_EQ(b.t.health(b.now).stops, 2u);
    Bench c; ask(c); c.at(1120); c.ack(176);                       // accepted, and then the passenger chose MANUAL again
    for (uint64_t s = 1130; s <= 4000; s += 10) { c.at(s); if (s % 50 == 0) c.good(MANUAL); c.tick(); }
    CHECK_EQ(c.cmds(176, float(HOLD)), 1); CHECK_EQ(c.t.health(c.now).stops, 0u);
    Bench d; ask(d); d.at(1200); d.hb(GUIDED, true); d.tick(); CHECK_EQ(d.t.health(d.now).stops, 2u);      // or left it and came back
    d.at(1300); d.hb(MANUAL, true); CHECK_EQ(d.t.health(d.now).stops, 0u);
}

TEST(only_the_connection_that_is_there_confirms_a_stop) {
    // the channel is replaced while the first of two reports of the old one is being handled
    Bench b; b.active(); b.at(1060); b.t.estop(b.now);
    b.batching = true; b.at(1065); b.hb(HOLD, true); b.deposit(); b.at(1066); b.hb(HOLD, false); b.deposit(); b.batching = false;
    bool once = false;
    b.on_event = [&](const Event& e) { if (e.kind == Ev::MODE && !once) { once = true; b.reopen(); b.got.clear(); } };
    b.at(1070); b.tick(); CHECK(once); CHECK(!b.t.estop_confirmed());
    b.at(1075); b.hb(GUIDED, true); b.tick();
    CHECK(starts(order(b), "FHZ")); b.at(1080); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    b.at(1100); b.hb(HOLD, false); CHECK(b.t.estop_confirmed()); CHECK(b.t.release(b.now) == Refuse::OK);
    // and while the very report is being handled
    Bench c; c.active(); c.at(1060); c.t.estop(c.now); c.on_event = [&](const Event& e) { if (e.kind == Ev::DISARMED) c.reopen(); };
    c.at(1070); c.batching = true; c.hb(HOLD, true); c.hb(GUIDED, false); c.batching = false; c.deliver(); c.at(1071); c.tick();
    CHECK(!c.t.estop_confirmed());
    // the reader replaces it while the report is on its way to the terminator
    Bench d; d.active(); d.at(1060); d.t.estop(d.now); d.reopen(); d.got.clear();
    mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = HOLD; h.base_mode = 1; h.system_status = 4; h.mavlink_version = 3;
    uint8_t f[mav::kMaxFrame]; const size_t n = mav::encode_msg(1, 1, 0, h, f);
    d.at(1070); d.t.on_bytes(f, n, d.now); CHECK(!d.t.estop_confirmed()); d.tick(); CHECK(starts(order(d), "FHZ"));
}

TEST(only_a_report_from_after_it_had_left_confirms_a_stop) {
    Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1060); b.t.estop(b.now);
    b.at(1055); b.batching = true; b.hb(HOLD, false); b.deposit(); b.at(1070); b.tick(); b.hb(HOLD, false); b.batching = false; b.deliver();
    CHECK(!b.t.estop_confirmed()); b.at(1080); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    b.blocked = false; b.tick(); CHECK(starts(order(b), "FHZ")); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    // disarmed in a third mode is no e-stop: someone can arm again and drive on
    b.at(1090); b.hb(LOITER, false); CHECK(!b.t.estop_confirmed()); CHECK_EQ(b.t.health(b.now).stops, 3u);
    // the two halves in two heartbeats are no proof
    b.at(1100); b.hb(GUIDED, false); CHECK(!b.t.estop_confirmed()); b.at(1200); b.hb(HOLD, true); CHECK(!b.t.estop_confirmed());
    b.at(1300); b.hb(HOLD, false); CHECK(b.t.estop_confirmed());
}

TEST(an_estop_after_a_confirmed_one_is_a_new_stop) {
    Bench b; b.active(); b.at(1060); b.t.estop(b.now); b.at(1070); b.hb(HOLD, false); b.tick(); CHECK(b.t.estop_confirmed());
    b.at(1080); b.hb(MANUAL, true); b.tick(); b.got.clear(); b.at(1090); b.tick(); CHECK_EQ(b.cmds(400), 0);     // by itself it leaves them alone
    b.at(1100); b.t.estop(b.now); CHECK(starts(order(b), "FHZ")); CHECK(!b.t.estop_confirmed()); CHECK_EQ(b.count(Ev::ESTOP), 2);
    CHECK(b.t.release(b.now) == Refuse::ESTOP);
}

TEST(an_ack_for_what_has_not_left_counts_for_nothing) {
    for (int result : {0, 1, 2}) {
        Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1060); b.t.disengage(b.now); b.at(1070); b.ack(176, uint8_t(result)); b.tick();
        b.blocked = false; b.at(1090); b.tick(); CHECK(starts(order(b), "HZ"));
    }
    Bench b; b.up(); b.got.clear(); b.blocked = true; b.at(1010); CHECK(b.t.engage(b.now) == Refuse::OK); b.tick();
    b.at(1020); b.ack(176); b.ack(400); CHECK_EQ(b.count(Ev::ACK), 0);        // nor is it shown as an answer
     b.at(1021); b.hb(GUIDED, true); b.at(1030); b.tick(); CHECK(b.t.drive() != Drive::ACTIVE);
    b.blocked = false; b.at(1050); b.cmd(0.5f, 1); b.tick(); b.at(1100); b.tick();
    CHECK(b.t.drive() != Drive::ACTIVE); CHECK_EQ(b.moving(), 0); CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
}

TEST(nothing_opposite_replaces_a_stop) {
    // the request itself is what notices that the commands have stopped
    Bench b; b.active(); for (uint64_t s = 1060; s <= 1310; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
    b.got.clear(); b.at(1350); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::STOPPING); b.tick();
    CHECK(starts(order(b), "HZ")); CHECK_EQ(b.cmds(176, float(MANUAL)), 0);
    Bench c; c.active(); c.got.clear(); c.blocked = true; c.at(1060); c.t.disengage(c.now); c.at(1070); CHECK(c.t.set_mode(MANUAL, c.now) == Refuse::STOPPING);
    c.blocked = false; c.at(1080); c.tick(); CHECK(starts(order(c), "HZ"));
    Bench d; d.up(); d.got.clear(); d.blocked = true; d.at(1010); d.t.disarm(d.now); d.at(1020); d.good(HOLD);
    CHECK(d.t.arm(d.now) == Refuse::STOPPING); CHECK(d.t.engage(d.now) == Refuse::STOPPING);
    d.blocked = false; d.at(1030); d.tick(); CHECK(starts(order(d), "D"));
}

TEST(a_hold_without_effect_is_asked_for_without_end) {
    for (int result : {-1, 4}) {
        Bench b; b.active(); b.got.clear(); b.at(1060); b.t.disengage(b.now); b.tick(); if (result >= 0) { b.at(1070); b.ack(176, uint8_t(result)); }
        for (uint64_t s = 1080; s <= 3300; s += 10) { b.at(s); if (s % 50 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); } b.tick(); }
        CHECK_EQ(b.cmds(176, float(HOLD)), 4); CHECK_EQ(b.moving(), 0);                        // 0, 0.5, 1 and 2 s after the stop
        CHECK_EQ(b.t.health(b.now).stops, 2u); CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 1);
        b.got.clear(); b.at(3310); b.reopen(); b.tick(); b.hb(GUIDED, true); b.tick(); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
        b.at(3400); b.good(HOLD); CHECK_EQ(b.t.health(b.now).stops, 0u); CHECK(b.t.engage(b.now) != Refuse::STOPPING);
    }
}

// The autopilot's MAVLink parser as the C library has it: it takes as many bytes as the header says, whatever they are,
// and loses all of them if the checksum is wrong. It does not know that Linux has reopened the device.
struct Plain {
    std::vector<uint8_t> f; std::vector<Got> got;
    void feed(const std::vector<uint8_t>& d, size_t from) {
        for (size_t i = from; i < d.size(); ++i) {
            if (f.empty() && d[i] != 0xFD) continue;
            f.push_back(d[i]);
            if (f.size() < 3 || f.size() < size_t(f[1]) + 12) continue;
            mav::Parser p; p.feed(f.data(), f.size(), [&](const mav::Frame& x) {
                Got g{x.msgid}; if (x.msgid == mav::CommandLong::ID) { const auto c = mav::CommandLong::unpack(x.payload); g.cmd = c.command; g.p1 = c.param1; g.p2 = c.param2; }
                got.push_back(g); });
            f.clear();
        }
    }
};

TEST(a_stop_gets_through_to_a_parser_that_still_holds_half_a_frame) {
    int swallowed = 0;
    for (long cut = 1; cut <= 64; ++cut) for (bool estop : {true, false}) {
        Bench b; b.active(); b.raw.clear(); b.at(1100); b.good(GUIDED); b.cmd(0.5f, 2);
        b.short_left = cut; b.on_write = [&] { if (b.short_left == cut) b.on_write = nullptr; };
        b.tick(); b.fail = EIO; b.tick(); b.fail = 0; b.short_left = -1; b.reopen();
        b.at(1101); b.tick(); b.at(1102); if (estop) b.t.estop(b.now);
        b.at(1103); b.hb(GUIDED, true); b.tick();
        Plain a; a.feed(b.raw, 0); const size_t first = a.got.size();
        swallowed += estop && first > 0 && !is_disarm(check::nth(a.got, 0), true);
        for (uint64_t s = 1110; s <= 1700; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
        Plain c; c.feed(b.raw, 0); int f = 0, h = 0, m = 0; for (auto& g : c.got) { f += is_disarm(g, true); h += is_hold(g); m += g.id == 84 && g.vx != 0; }
        CHECK(h >= 1); if (estop) CHECK(f >= 1);
        CHECK_EQ(m, 0);
    }
    CHECK(swallowed > 20);                                         // the case is real: without the retry the first one is lost
}

TEST(the_normal_requests_carry_the_custom_mode_flag) {
    Bench b; b.engaging(); b.at(1060); b.t.disengage(b.now); b.tick(); b.at(1100); b.hb(HOLD, true);
    b.at(3300); b.good(HOLD); b.att(); b.at(3310); b.good(HOLD); b.att(); b.tick(); (void)b.t.set_mode(MANUAL, b.now); b.tick();
    int modes = 0; for (auto& g : b.got) if (g.cmd == 176) { ++modes; CHECK_EQ(g.p1, 1.0f); }
    CHECK(modes >= 3); CHECK(b.cmds(176, float(GUIDED)) == 1 && b.cmds(176, float(MANUAL)) == 1 && b.cmds(176, float(HOLD)) >= 1);
}

TEST(a_setpoint_carries_the_time_of_its_command) {
    Bench b; b.active(); b.got.clear();
    for (uint64_t s = 1060; s <= 1310; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
    CHECK(b.sps().size() >= 4); for (auto& g : b.sps()) CHECK_EQ(g.date, 1020u);               // not of the sending
    b.got.clear(); b.at(1320); b.tick(); CHECK(!b.sps().empty()); CHECK_EQ(check::last(b.sps()).date, 1320u);       // a stop's zero is made now
    Bench c; c.up(); c.at(1ull << 32); c.t.estop(c.now);           // 0 means undated: a clock that reads 0 is sent as 1
    CHECK_EQ(c.sps().size(), size_t(1)); if (!c.sps().empty()) CHECK_EQ(check::nth(c.sps(), 0).date, 1u);
}

CHECK_MAIN()
