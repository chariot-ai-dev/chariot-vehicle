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
int too_old(const Bench& b) { int k = 0; for (auto& g : b.got) k += g.id == 84 && (g.vx != 0 || g.w != 0) && g.date && g.ms - g.date >= 300; return k; }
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
    Bench b(k); b.dates = false; b.active(); bool once = false;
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
    CHECK_EQ(b.cmds(400, 21196.0f), 5);                            // 6100, 6600, 7100 and each second, but not 10 s after it was asked for
    CHECK(b.t.health(b.now).stop_tries >= 5); CHECK_EQ(b.t.health(b.now).stop_age_ms, uint64_t(16100 - 1060)); CHECK_EQ(b.count(Ev::ACK_TIMEOUT), 2);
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

TEST(an_estop_that_never_left_still_stands) {
    Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1060); b.t.estop(b.now);
    for (uint64_t s = 1070; s <= 30000; s += 10) { b.at(s); b.tick(); }
    b.blocked = false;
    for (uint64_t s = 30010; s <= 60000; s += 10) { b.at(s); b.tick(); }
    CHECK_EQ(b.cmds(400, 21196.0f), 0); CHECK_EQ(b.cmds(176, float(HOLD)), 0); CHECK_EQ(b.t.health(b.now).stops, 3u);        // who drives by now is not known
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
    // e-stop: HOLD ends, the disarm goes on. On a new connection the person has the chair, and it stands
    Bench b; b.active(); b.got.clear(); b.at(1060); b.t.estop(b.now); b.at(1100); b.hb(MANUAL, true);
    for (uint64_t s = 1110; s <= 4000; s += 10) { b.at(s); if (s == 2500) b.reopen(); if (s % 50 == 0 && s != 2500) b.good(MANUAL); b.tick(); }
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(400, 21196.0f), 3); CHECK(!b.t.estop_confirmed()); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    // not even if the disarm was accepted
    Bench k; k.active(); k.got.clear(); k.at(1060); k.t.estop(k.now); k.at(1070); k.ack(400); k.at(1100); k.hb(MANUAL, true); k.tick();
    CHECK(k.t.health(k.now).stops & 1u); for (uint64_t s = 1110; s <= 3000; s += 10) { k.at(s); k.tick(); } CHECK(k.cmds(400, 21196.0f) >= 2);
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
    CHECK(starts(order(b), "HZ")); CHECK_EQ(b.cmds(400, 21196.0f), 1); b.at(1080); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    b.at(1100); b.hb(HOLD, false); CHECK(b.t.estop_confirmed()); CHECK(b.t.release(b.now) == Refuse::OK);
    // and while the very report is being handled
    Bench c; c.active(); c.at(1060); c.t.estop(c.now); c.on_event = [&](const Event& e) { if (e.kind == Ev::DISARMED) c.reopen(); };
    c.at(1070); c.batching = true; c.hb(HOLD, true); c.hb(GUIDED, false); c.batching = false; c.deliver(); c.at(1071); c.tick();
    CHECK(!c.t.estop_confirmed());
    // the reader replaces it while the report is on its way to the terminator
    Bench d; d.active(); d.at(1060); d.t.estop(d.now); d.reopen(); d.got.clear();
    mav::Heartbeat h; h.type = 10; h.autopilot = 3; h.custom_mode = HOLD; h.base_mode = 1; h.system_status = 4; h.mavlink_version = 3;
    uint8_t f[mav::kMaxFrame]; const size_t n = mav::encode_msg(1, 1, 0, h, f);
    d.at(1070); d.t.on_bytes(f, n, d.now); CHECK(!d.t.estop_confirmed()); d.tick(); CHECK(starts(order(d), "HZ")); CHECK_EQ(d.cmds(400), 0);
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

// ---- 7. every single write is decided (the third review's traces) ----------------------------------------------

TEST(the_rest_of_a_frame_waits_for_what_is_unread) {
    for (long cut : {1L, 40L, 64L}) {
        Bench b; b.active(); b.at(1100); bool once = false;
        b.on_write = [&] { if (!once) { once = true; b.piece = cut; b.arrives([&] { b.rc(1800); }); } };
        b.tick(); CHECK(once); CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.moving(), 0); CHECK(starts(order(b), "HZ"));
        CHECK_EQ(b.rx.stats().crc_errors, uint64_t(1));            // it ended, and with a wrong checksum
        // nothing that forbids it: it goes on after that, whole
        Bench g; g.active(); g.at(1100); once = false;
        g.on_write = [&] { if (!once) { once = true; g.piece = cut; g.arrives([&] { g.good(GUIDED); }); } };
        g.tick(); CHECK_EQ(g.moving(), 1); CHECK_EQ(g.rx.stats().crc_errors, uint64_t(0));
    }
    for (bool engage : {false, true}) for (long cut : {4L, 43L}) {
        Bench b; b.up(engage); b.got.clear(); b.at(1010); CHECK((engage ? b.t.engage(b.now) : b.t.arm(b.now)) == Refuse::OK); bool once = false;
        b.on_write = [&] { if (!once) { once = true; b.piece = cut; b.arrives([&] { b.rc(1800); }); } };
        b.at(1020); b.tick(); CHECK(once); CHECK_EQ(b.cmds(400, 0), 0); CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
        CHECK_EQ(b.count(Ev::WITHDRAWN), 1); if (!engage) CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::STICKS)); CHECK_EQ(b.rx.stats().crc_errors, uint64_t(1));
    }
}

TEST(input_without_end_does_not_hold_a_stop_back) {
    for (long cut : {1L, 9L, 43L}) {
        // something has always just been read, and the channel takes a stop in pieces
        Bench b; b.active(); b.got.clear(); b.at(1060); b.on_try = [&] { b.arrives([&] { b.rc(); }); };
        b.piece = cut; b.every = true; b.t.estop(b.now); CHECK(order(b) == "FHZ");
        // it is behind the first part of a frame that is still right: that one ends without waiting
        Bench c; c.up(); c.got.clear(); c.at(1990); c.good(HOLD); c.at(2000); c.short_left = std::min(cut, 20L); c.tick(); CHECK(c.got.empty());
        c.short_left = -1; c.on_try = [&] { c.arrives([&] { c.rc(); }); }; c.arrives([&] { c.rc(); });
        c.at(2010); c.t.estop(c.now); CHECK(order(c) == "hFHZ"); CHECK_EQ(c.rx.stats().crc_errors, uint64_t(0));
        // or behind motion, which ends at once and is not valid
        Bench d; d.active(); d.at(1100); d.short_left = cut; d.tick(); d.got.clear();
        d.short_left = -1; d.on_try = [&] { d.arrives([&] { d.rc(); }); }; d.arrives([&] { d.rc(); });
        d.at(1110); d.t.disengage(d.now); CHECK(order(d) == "HZ"); CHECK_EQ(d.rx.stats().crc_errors, uint64_t(1));
    }
}

TEST(an_interrupted_write_is_decided_anew) {
    // the first attempt is interrupted, and the interruption takes long (1100 to 1500, the command is of 1020)
    for (long part : {0L, 30L}) {
        Bench b; b.active(); b.at(1100); int tries = 0;
        if (part) { b.short_left = part; b.tick(); b.short_left = -1; }
        b.on_try = [&] { if (tries++ == 0) { b.intr = 1; b.now = 1500; } };
        b.tick(); CHECK(tries >= 2); CHECK_EQ(b.moving(), 0); CHECK_EQ(too_old(b), 0); CHECK(b.t.drive() == Drive::IDLE); CHECK(starts(order(b), "HZ"));
        // or something has been read meanwhile
        Bench c; c.active(); c.at(1100); tries = 0;
        if (part) { c.short_left = part; c.tick(); c.short_left = -1; }
        c.on_try = [&] { if (tries++ == 0) { c.intr = 1; c.arrives([&] { c.rc(1800); }); } };
        c.tick(); CHECK_EQ(c.moving(), 0); CHECK(c.t.drive() == Drive::YIELDED); CHECK(starts(order(c), "HZ"));
    }
    // a stop is written again at once, and an interruption without end is no endless loop
    Bench s; s.active(); s.got.clear(); s.at(1060); s.intr = 5; s.t.estop(s.now); CHECK(order(s) == "FHZ");
    Bench e; e.active(); e.got.clear(); e.at(1060); e.intr = 100000; e.t.estop(e.now); CHECK(e.got.empty());
    e.intr = 0; e.at(1070); e.tick(); CHECK(starts(order(e), "FHZ"));
}

TEST(no_time_passes_unnoticed_before_a_write) {
    // the thread loses the processor for 90 ms, wherever it looks at the clock: the command (of 1020) is then too old
    int late = 0;
    for (int at = 1; at <= 20; ++at) for (long part : {0L, 30L}) {
        Bench b; b.active(); for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); if (s < 1300) b.tick(); }
        b.got.clear(); if (part) { b.short_left = part; b.tick(); b.short_left = -1; }
        int reads = 0; b.on_clock = [&] { if (++reads == at) { b.now += 90; ++late; } };
        b.at(1310); b.tick(); CHECK_EQ(too_old(b), 0);
    }
    CHECK(late >= 6);
    // and after everything else has been looked at, right before the write: a new frame, the rest of one
    for (int what = 0; what < 2; ++what) {
        Bench b; b.active(); for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); if (s < 1300) b.tick(); }
        b.got.clear(); if (what) { b.short_left = 30; b.tick(); b.short_left = -1; }
        bool once = false; b.via.asked = [&] { if (!once) { once = true; b.now += 90; } };
        b.at(1310); b.tick(); CHECK(once); CHECK_EQ(b.moving(), 0); CHECK_EQ(too_old(b), 0); CHECK(b.t.drive() == Drive::IDLE);
    }
    for (long cut : {10L, 44L + 20L}) {
        Bench b; b.active(); b.got.clear(); b.at(1060); b.short_left = cut; b.t.disengage(b.now); b.got.clear(); b.short_left = 0;
        b.at(cut == 10 ? 11040 : 1150); b.short_left = -1; bool once = false; b.via.asked = [&] { if (!once) { once = true; b.now += 20; } };
        b.t.poll(b.now); CHECK(once); CHECK_EQ(b.cmds(176), 0); CHECK_EQ(b.rx.stats().crc_errors, uint64_t(1));
    }
}

TEST(the_rest_of_a_stop_is_not_sent_into_silence_either) {
    auto silent = [](Bench& b, uint64_t end) { b.short_left = 0; for (uint64_t s = b.now + 10; s <= end; s += 10) { b.at(s); b.tick(); } b.short_left = -1; };
    for (long cut : {9L, 43L}) {
        Bench b; b.active(); b.got.clear(); b.at(1060); b.short_left = cut; b.t.disengage(b.now); silent(b, 11100);
        b.at(11110); b.tick(); CHECK(order(b).find('H') == std::string::npos); CHECK(order(b).find('Z') == std::string::npos);
        CHECK_EQ(b.rx.stats().crc_errors, uint64_t(1)); CHECK_EQ(b.t.health(b.now).stops, 2u);
        b.at(11200); b.hb(GUIDED, true); CHECK_EQ(b.cmds(176, float(HOLD)), 1);                // it stands: heard again, it goes out
        Bench c; c.active(); c.got.clear(); c.at(1060); c.short_left = cut; c.t.disengage(c.now); silent(c, 11040);
        c.at(11049); c.tick(); CHECK_EQ(c.cmds(176, float(HOLD)), 1);                          // 9999 ms after the heartbeat
        // half a forced disarm is unsent, and stands
        Bench f; f.active(); f.got.clear(); f.at(1060); f.short_left = cut; f.t.estop(f.now); silent(f, 11100);
        f.at(11110); f.tick(); CHECK_EQ(f.cmds(400), 0); CHECK_EQ(f.rx.stats().crc_errors, uint64_t(1)); CHECK_EQ(f.cmds(176), 0);
        f.at(11200); f.hb(GUIDED, true); CHECK(starts(order(f).substr(order(f).find('F')), "FH"));
    }
}

TEST(the_rest_of_a_zero_is_judged_too) {
    for (int why = 0; why < 3; ++why) for (long cut : {2L, 20L, 40L}) {
        Bench b; b.active(); b.got.clear(); b.at(1060); b.short_left = 44 + cut; b.t.disengage(b.now); CHECK(order(b) == "H");
        b.got.clear(); b.short_left = 0;
        if (why == 0) { b.at(1159); b.short_left = -1; b.tick(); CHECK(starts(order(b), "Z")); CHECK_EQ(check::nth(b.sps(), 0).date, 1060u); continue; }       // still right
        if (why == 1) { b.at(1160); b.short_left = -1; b.tick(); CHECK_EQ(int(b.sps().size()), 1); CHECK_EQ(check::nth(b.sps(), 0).date, 1160u); }    // too old: a new one
        if (why == 2) { b.at(1100); b.hb(HOLD, true); b.short_left = -1; b.tick(); CHECK_EQ(int(b.sps().size()), 0); CHECK_EQ(b.t.health(b.now).stops, 0u); }   // HOLD is shown
        CHECK_EQ(b.rx.stats().crc_errors, uint64_t(1));
    }
}

TEST(a_call_from_a_callback_does_not_renew_what_has_passed) {
    // the command is of 1050; the callback of an ACK that was handled at 1349 brings the next one at 1350
    for (int what = 0; what < 3; ++what) for (uint64_t at : {uint64_t(1349), uint64_t(1350), uint64_t(1500)}) {
        Bench b; b.active(); b.cmd(0.5f, 2);
        for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
        CHECK(b.t.drive() == Drive::ACTIVE); b.got.clear(); bool once = false;
        b.on_event = [&](const Event& e) {
            if (e.kind != Ev::ACK || once) return;
            once = true; b.now = at;
            if (what == 1) b.t.tick(b.now);
            if (what == 2) { b.batching = true; b.good(GUIDED); b.batching = false; b.t.on_bytes(b.batch.data(), b.batch.size(), b.now); b.batch.clear(); }
            b.cmd(0.5f, 3);
        };
        b.at(1348); b.ack(511, 2); CHECK(once);
        b.at(std::max<uint64_t>(b.now, 1350)); b.tick(); b.at(b.now + 50); b.tick();
        CHECK(b.t.drive() == (at < 1350 ? Drive::ACTIVE : Drive::IDLE)); CHECK_EQ(b.moving() > 0, at < 1350);
        if (at >= 1350) CHECK(starts(order(b), "HZ"));
    }
}

TEST(a_command_that_waited_does_not_renew_what_has_passed) {
    // the control thread took the time, and lost the processor before it handed the command over
    for (uint64_t real : {uint64_t(1349), uint64_t(1350)}) for (bool ackermann : {false, true}) {
        Config k; k.accept_ackermann = true;
        Bench b(k); b.active(); if (!ackermann) b.cmd(0.5f, 2);
        if (ackermann) { b.t.disengage(b.now); b.hb(HOLD, true); b.at(1051); b.good(HOLD); CHECK(b.t.engage(b.now) == Refuse::OK); b.tick(); b.ack(176); b.at(1052); b.hb(GUIDED, true); b.tick();
            CHECK(b.t.drive() == Drive::ACTIVE); b.t.set_cmd(SteerCmd{0.5f, 0, 0, 1050 + 2, 2}, b.now); }
        const uint64_t late = ackermann ? 2 : 0;
        for (uint64_t s = 1060; s <= 1300; s += 10) { b.at(s); if (s % 50 == 0) b.good(GUIDED); b.tick(); }
        CHECK(b.t.drive() == Drive::ACTIVE); b.got.clear(); b.at(real + late);
        if (ackermann) b.t.set_cmd(SteerCmd{0.5f, 0, 0, 1349, 3}, 1349); else b.t.set_cmd(TwistCmd{0.5f, 0, 1349, 3}, 1349);
        CHECK(b.t.drive() == (real < 1350 ? Drive::ACTIVE : Drive::IDLE));
    }
}

TEST(an_ack_from_before_a_hold_left_is_not_its_answer) {
    // MANUAL was asked for and is acknowledged at 1105; HOLD leaves at 1110 and gets lost; only then the ACK is handled
    for (uint64_t read : {uint64_t(1105), uint64_t(1115)}) {
        Bench b; b.up(); b.at(1100); b.hb(MANUAL, true); b.tick(); b.at(1101); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::OK); b.tick(); b.got.clear();
        b.at(1110); CHECK(b.t.set_mode(HOLD, b.now) == Refuse::OK); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
        b.at(read); b.arrives([&] { b.ack(176); }); b.at(1120); b.tick();
        b.at(1200); b.hb(MANUAL, true); CHECK_EQ(b.t.health(b.now).stops, read == 1105 ? 2u : 0u);
    }
    // nor is one an answer to a GUIDED that left after it was read
    Bench c; c.up(); c.at(1010); CHECK(c.t.engage(c.now) == Refuse::OK); c.tick(); c.at(1005); c.arrives([&] { c.ack(176); });
    c.at(1020); c.hb(GUIDED, true); c.tick(); CHECK(c.t.drive() == Drive::ENGAGING); c.at(1030); c.ack(176); c.tick(); CHECK(c.t.drive() == Drive::ACTIVE);
}

TEST(what_left_on_the_old_connection_proves_nothing_on_the_new_one) {
    Bench b; b.active(); b.got.clear(); b.at(1060); b.t.estop(b.now); CHECK(starts(order(b), "FHZ"));
    b.reopen(); b.blocked = true; b.got.clear(); b.at(1070); b.hb(HOLD, false); b.tick();
    CHECK(!b.t.estop_confirmed()); CHECK_EQ(b.t.health(b.now).stops, 3u); b.at(1080); CHECK(b.t.release(b.now) == Refuse::ESTOP); CHECK(b.got.empty());
    b.blocked = false; b.at(1090); b.tick(); CHECK(starts(order(b), "FHZ")); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    b.at(1100); b.hb(HOLD, false); CHECK(b.t.estop_confirmed()); CHECK(b.t.release(b.now) == Refuse::OK);
    // the same for a HOLD and an ordinary disarm
    for (bool disarm : {false, true}) {
        Bench c; c.up(); c.got.clear(); c.at(1060); if (disarm) c.t.disarm(c.now); else c.t.set_mode(HOLD, c.now); CHECK(!c.got.empty());
        c.reopen(); c.blocked = true; c.got.clear(); c.at(1070); c.hb(HOLD, false); c.tick(); CHECK(c.t.health(c.now).stops != 0u);
        c.blocked = false; c.at(1080); c.tick(); CHECK(starts(order(c), disarm ? "D" : "H")); c.at(1090); c.hb(HOLD, false); CHECK_EQ(c.t.health(c.now).stops, 0u);
    }
    // after 10 s nothing goes out on it before a heartbeat
    Bench d; d.active(); d.at(1060); d.t.estop(d.now); for (uint64_t s = 1070; s <= 15000; s += 10) { d.at(s); d.tick(); }
    d.got.clear(); d.reopen(); for (uint64_t s = 15010; s <= 40000; s += 10) { d.at(s); d.tick(); }
    CHECK_EQ(d.cmds(400), 0); CHECK_EQ(d.cmds(176), 0); d.at(40010); d.hb(GUIDED, true); CHECK_EQ(d.cmds(400, 21196.0f), 1); CHECK_EQ(d.cmds(176, float(HOLD)), 1);
}

TEST(a_manual_from_before_the_request_does_not_answer_it) {
    const uint32_t from_drive = 6u;                                // HOLD and disarm
    {
        Bench b; b.active(); b.got.clear(); b.blocked = true; b.at(1055); b.arrives([&] { b.hb(MANUAL, true); });
        b.at(1060); b.t.disarm(b.now); CHECK_EQ(b.t.health(b.now).stops, from_drive);
        b.at(1070); b.tick(); CHECK_EQ(b.t.health(b.now).stops, from_drive); b.blocked = false; b.at(1080); b.tick();
        CHECK(starts(order(b), "HD")); for (auto& g : b.got) CHECK(!is_disarm(g, true));
        // the passenger keeps the chair, or takes it again: nothing goes on after that, and nothing is ever forced
        for (uint64_t s = 1090; s <= 6000; s += 10) { b.at(s); if (s % 100 == 0) b.good(MANUAL); b.tick(); }
        CHECK_EQ(b.t.health(b.now).stops, 0u); CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(400, 0), 1); CHECK_EQ(b.cmds(400, 21196.0f), 0);
    }
    // read in the same millisecond: it may have been before. One millisecond later it was after
    for (uint64_t read : {uint64_t(1060), uint64_t(1061)}) {
        Bench b; b.active(); b.blocked = true; b.at(1060); b.t.disarm(b.now); b.at(read); b.arrives([&] { b.hb(MANUAL, true); });
        b.at(1070); b.tick(); CHECK_EQ(b.t.health(b.now).stops, read == 1060 ? from_drive : 0u);
    }
    // a HOLD asked for in a mode that was MANUAL already, only we had not seen it: that MANUAL, seen again, is no answer
    Bench c; c.up(); c.got.clear(); c.blocked = true; c.at(1055); c.arrives([&] { c.hb(MANUAL, true); }); c.at(1060); CHECK(c.t.set_mode(HOLD, c.now) == Refuse::OK);
    c.at(1100); c.hb(MANUAL, true); c.tick(); CHECK_EQ(c.t.health(c.now).stops, 2u); c.blocked = false; c.at(1110); c.tick(); CHECK_EQ(c.cmds(176, float(HOLD)), 1);
}

TEST(sticks_and_then_manual_in_one_report_leave_the_person_the_chair) {
    // what the connector noticed itself in these bytes is older than the rest of them
    for (bool late : {false, true}) {
        Bench b; b.active(); b.got.clear(); b.at(1100); b.arrives([&] { b.rc(1800); b.hb(MANUAL, true); });
        if (late) { b.at(1120); b.t.poll(b.now); }                 // handled late, after the clock was looked at
        b.tick(); CHECK(b.t.drive() == Drive::YIELDED); CHECK_EQ(b.cmds(176), 0); CHECK_EQ(b.cmds(400), 0); CHECK_EQ(b.t.health(b.now).stops, 0u);
    }
    // the bytes that end a pause: the gap was before them
    Bench c; c.active(); c.got.clear(); c.at(1400); c.good(MANUAL); c.tick(); CHECK_EQ(c.cmds(176), 0); CHECK_EQ(c.t.health(c.now).stops, 0u);
}

TEST(an_answer_from_before_the_request_is_none) {
    // an arm without an ACK, and a report "armed" that was read before it had left
    Bench b; b.up(false); b.at(1010); CHECK(b.t.arm(b.now) == Refuse::OK); b.tick(); CHECK_EQ(b.cmds(400), 1);
    b.at(1005); b.arrives([&] { b.hb(HOLD, true); }); b.at(1020); b.tick(); for (uint64_t s = 1030; s <= 1600; s += 10) { b.at(s); b.tick(); }
    int said = 0; for (auto& e : b.evs) said += e.kind == Ev::ACK_TIMEOUT && e.code == 400; CHECK_EQ(said, 1);
}

TEST(a_mode_that_waits_does_not_follow_a_stop) {
    // an engage ends unanswered, MANUAL is asked for and waits, and then our GUIDED comes through after all: HOLD
    Bench b; b.engaging(); for (uint64_t s = 1020; s <= 4100; s += 10) { b.at(s); if (s % 50 == 0) b.good(HOLD); b.tick(); }
    CHECK(b.t.drive() == Drive::IDLE); b.got.clear(); b.blocked = true; b.at(4110); CHECK(b.t.set_mode(MANUAL, b.now) == Refuse::OK); b.tick();
    b.at(4120); b.hb(GUIDED, true); b.blocked = false; b.at(4130); b.tick(); b.at(4140); b.tick();
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(176, float(MANUAL)), 0); CHECK_EQ(b.reason(Ev::WITHDRAWN), int(Refuse::STOPPING));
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

// ---- 8. the date in a setpoint: the controller's own clock, echoed ---------------------------------------------

namespace {
// what the chair's controller does with a date: 0 is refused, 300 ms is the oldest, 20 ms ahead the youngest
bool taken(uint32_t ctl, uint32_t date) { const int32_t a = int32_t(ctl - date); return date != 0 && a >= -20 && a <= 300; }
}  // namespace

TEST(a_setpoint_carries_the_controllers_time_of_its_command) {
    // the two clocks have nothing to do with each other, and either may wrap in the middle
    for (long lead : {0L, 7000L, -7000L, 1000L + 1600L, -(1L << 32) + 2600L, 1L << 31, (1L << 31) + 1500L}) {
        Bench b; b.lead = lead; b.active(); b.got.clear(); int ok = 0, no = 0;
        for (uint64_t s = 1060; s <= 4000; s += 10) {
            b.at(s); if (s % 50 == 0) { b.good(GUIDED); if (s % 200 == 0) b.cmd(0.5f, uint32_t(s)); }
            const size_t n = b.sps().size(); b.tick();
            for (size_t i = n; i < b.sps().size(); ++i) {
                const Got g = b.sps()[i]; (taken(b.ctl(), g.date) ? ok : no)++;
                const uint64_t made = s < 1200 ? 1020 : s / 200 * 200;             // of the command, not of the sending
                const uint32_t want = uint32_t(long(made) - lead); CHECK_EQ(g.date, want ? want : 1u);
            }
        }
        CHECK(ok > 50); CHECK_EQ(no, 0);
        // a stop's zero is made now
        b.got.clear(); b.at(4010); b.t.disengage(b.now); CHECK_EQ(b.sps().size(), size_t(1)); CHECK_EQ(check::nth(b.sps(), 0).date, b.ctl());
    }
    Bench z; z.lead = 1100; z.active(); z.at(1100); z.att(); z.got.clear(); z.t.disengage(z.now);       // exactly 0 would mean: no date
    CHECK_EQ(z.sps().size(), size_t(1)); CHECK_EQ(check::nth(z.sps(), 0).date, 1u);
}

TEST(a_date_is_never_younger_than_its_command) {
    // reports are held up on their way: the least delayed one of the last second counts, and for no longer
    auto late = [](Bench& b, uint64_t delay) { b.att(uint32_t(b.now - delay)); };
    Bench b; b.active(); b.got.clear(); b.at(1100); late(b, 3); b.at(1200); late(b, 80); b.at(1290); late(b, 0); b.at(1300); late(b, 8); b.t.disengage(b.now);
    CHECK_EQ(check::nth(b.sps(), 0).date, 1300u);
    // 999 ms after it was read the best one still counts; then the next best
    for (uint64_t at : {uint64_t(2099), uint64_t(2100)}) {
        Bench c; c.up(); c.at(1100); late(c, 5); for (uint64_t s = 1250; s <= 2050; s += 50) { c.at(s); late(c, s == 2000 ? 40 : 90); }
        c.got.clear(); c.at(at); c.t.estop(c.now); CHECK_EQ(c.sps().size(), size_t(1)); CHECK_EQ(check::nth(c.sps(), 0).date, uint32_t(at == 2099 ? at - 5 : at - 40));
    }
    // read at 2100, handled at 2150: the time of the reading counts
    Bench d; d.up(); d.at(2100); d.arrives([&] { late(d, 0); }); d.at(2150); d.t.poll(d.now); d.tick(); d.got.clear(); d.t.estop(d.now); CHECK_EQ(check::nth(d.sps(), 0).date, 2150u);
    // the wrap of the controller's clock is no restart: the best one from before it still counts
    Bench w; w.lead = 2100; w.up(); w.at(2095); w.att(); w.at(2150); w.att(w.ctl() - 30); w.got.clear(); w.at(2160); w.t.estop(w.now); CHECK_EQ(check::nth(w.sps(), 0).date, 60u);
    // our clock stood still for 400 ms while the controller's ran (a suspend): older for a moment, never younger
    Bench e; e.active(); e.at(1100); e.att(); e.lead = -400; e.got.clear(); e.at(1110); e.t.disengage(e.now); CHECK_EQ(check::nth(e.sps(), 0).date, 1110u);
    e.at(1160); e.att(); e.tick(); CHECK_EQ(check::last(e.sps()).date, 1560u);
}

TEST(whatever_the_delays_no_date_is_younger_than_its_command) {
    // reports up to 400 ms late, handled up to 9 ms after they were read, on clocks that wrap somewhere
    uint32_t x = 1; auto rnd = [&](uint32_t n) { x = x * 1664525u + 1013904223u; return (x >> 8) % n; };
    int dated = 0;
    for (int run = 0; run < 60; ++run) {
        Bench b; b.dates = false; b.lead = 1000 - (1L << 32) + long(rnd(6000)); if (run % 3 == 0) b.lead = long(rnd(1u << 31)); b.active();
        uint32_t stamp = b.ctl(); uint64_t made = 1020;
        for (uint64_t s = 1060; s <= 6000; s += 10) {
            b.at(s); const uint32_t t = b.ctl() - rnd(rnd(4) ? 8 : 400);
            if (s % 50 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); made = s; }
            if (rnd(4) == 0 && int32_t(t - stamp) > 0) { stamp = t; b.arrives([&] { b.att(t); }); b.at(s + rnd(10)); }
            const size_t n = b.sps().size(); b.tick();
            for (size_t i = n; i < b.sps().size(); ++i) {
                const Got g = b.sps()[i]; if (!g.date || g.vx == 0) continue;
                ++dated; CHECK(int32_t(uint32_t(long(made) - b.lead) - g.date) >= 0 || (g.date == 1 && uint32_t(long(made) - b.lead) == 0)); CHECK(int32_t(uint32_t(long(made) - b.lead) - g.date) <= 400);
            }
        }
    }
    CHECK(dated > 3000);
}

TEST(without_a_report_of_the_last_second_the_drive_ends) {
    // everything else goes on: heartbeats, sticks, EKF, commands
    auto others = [](Bench& b, uint64_t end) { for (uint64_t s = b.now + 10; s <= end; s += 10) { b.at(s); if (s % 50 == 0) { b.dates = false; b.good(b.t.state().mode); b.cmd(0.5f, uint32_t(s)); } b.tick(); } };
    Bench b; b.active(); b.at(1100); b.good(GUIDED); others(b, 2090); CHECK(b.t.drive() == Drive::ACTIVE); b.got.clear(); b.at(2099); b.tick(); CHECK(b.t.drive() == Drive::ACTIVE);
    b.at(2100); b.tick(); CHECK(b.t.drive() == Drive::IDLE); CHECK_EQ(b.count(Ev::DATA_STALE), 1); CHECK_EQ(b.cmds(176, float(HOLD)), 1);
    const size_t n = b.sps().size(); others(b, 2400); CHECK(b.sps().size() > n); CHECK_EQ(b.moving(n), 0);
    for (auto& g : b.sps()) if (g.vx != 0) CHECK(g.date != 0);
    for (size_t k = n; k < b.sps().size(); ++k) CHECK_EQ(b.sps()[k].date, 0u);        // the zeros go out all the same
    // it does not go on by itself, and no engage begins without one
    b.at(2410); b.hb(HOLD, true); b.att(); others(b, 2600); CHECK(b.t.drive() == Drive::IDLE);
    others(b, 3500); CHECK(b.t.engage(b.now) == Refuse::STALE_DATA); b.att(); CHECK(b.t.engage(b.now) == Refuse::OK);
    // one that comes to its end while the handshake is going on
    Bench h; h.up(); h.at(1900); h.dates = false; h.good(HOLD); h.tick(); CHECK(h.t.engage(h.now) == Refuse::OK); h.tick(); h.at(1950); h.ack(176); h.at(2010); h.hb(GUIDED, true); h.tick();
    CHECK(h.t.drive() == Drive::IDLE); CHECK_EQ(h.moving(), 0); CHECK_EQ(h.cmds(176, float(HOLD)), 1);
    // a new connection starts without one, whatever the old one had
    Bench c; c.active(); c.at(1100); c.att(); c.reopen(); c.got.clear(); c.at(1110); c.tick(); CHECK(!c.sps().empty()); for (auto& g : c.sps()) CHECK_EQ(g.date, 0u);
    c.at(1200); c.good(GUIDED); c.at(1260); c.tick(); CHECK_EQ(check::last(c.sps()).date, 1260u);
    // a report that is no number, and one of somebody else, say nothing
    Bench d; d.up(); d.at(1900); { mav::Attitude a; a.time_boot_ms = 5000; a.roll = NAN; d.rxm(a); uint8_t f[mav::kMaxFrame]; a.roll = 0; const size_t n = mav::encode_msg(2, 1, 0, a, f); d.batch.assign(f, f + n); d.deliver(); }
    d.at(2010); d.got.clear(); d.t.estop(d.now); CHECK_EQ(check::nth(d.sps(), 0).date, 0u);
}

TEST(a_controller_that_started_again_has_another_clock) {
    // back by a little or by a lot: what was known is of the clock before
    for (uint32_t back : {1u, 500u, 1500u, 3000u}) {
        Bench b; b.lead = -100000; b.active(); b.at(1100); b.att(); b.at(1150); b.lead += long(back) + 50; b.hb(GUIDED, true); b.att();
        b.got.clear(); b.at(1160); b.t.estop(b.now); CHECK(!b.sps().empty());
        for (auto& g : b.sps()) CHECK(g.date == 0 || int32_t(b.ctl() - g.date) >= 0);
        b.at(1200); b.hb(HOLD, true); b.att(); b.at(1210); b.t.disengage(b.now); b.got.clear(); b.at(1220); b.att(); b.t.set_mode(HOLD, b.now); b.tick();
        for (auto& g : b.sps()) CHECK(g.date == 0 || int32_t(b.ctl() - g.date) >= 0);
    }
}

// ---- 9. a GUIDED that has left can still take effect ----------------------------------------------------------------

TEST(a_guided_that_takes_effect_after_a_takeover_is_undone) {
    using Act = void (*)(Bench&);
    const std::vector<std::pair<const char*, Act>> ends = {
        {"sticks, then MANUAL", [](Bench& b) { b.arrives([&] { b.rc(1800); b.hb(MANUAL, true); }); }},
        {"MANUAL, then sticks", [](Bench& b) { b.arrives([&] { b.hb(MANUAL, true); b.rc(1800); }); }},
        {"MANUAL only", [](Bench& b) { b.arrives([&] { b.hb(MANUAL, true); }); }},
        {"an ACK of something before", [](Bench& b) { b.arrives([&] { b.ack(176); b.rc(1800); b.hb(MANUAL, true); }); }},
        {"disengage", [](Bench& b) { b.t.disengage(b.now); b.at(1035); b.hb(MANUAL, true); }},
        {"disarm", [](Bench& b) { b.t.disarm(b.now); b.at(1035); b.hb(MANUAL, true); }},
        {"set_mode HOLD", [](Bench& b) { b.t.set_mode(HOLD, b.now); b.at(1035); b.hb(MANUAL, true); }},
        {"e-stop", [](Bench& b) { b.t.estop(b.now); b.at(1035); b.hb(MANUAL, false); CHECK(b.t.estop_confirmed()); }},
        {"a refused other engage", [](Bench& b) { b.arrives([&] { b.hb(MANUAL, true); }); b.tick(); CHECK(b.t.release(b.now) == Refuse::OK); b.at(1040); b.hb(HOLD, true); b.blocked = true;
                                                  CHECK(b.t.engage(b.now) == Refuse::OK); b.tick(); b.at(1050); b.hb(MANUAL, true); b.blocked = false; }},
        {"a new connection", [](Bench& b) { b.reopen(); b.tick(); b.at(1040); b.hb(MANUAL, true); }},
    };
    for (auto& [name, end] : ends) {
        Bench b; b.engaging(); CHECK_EQ(b.cmds(176, float(GUIDED)), 1); b.at(1030); end(b); b.tick(); b.got.clear();
        b.at(1500); b.hb(GUIDED, true); b.tick();
        if (b.cmds(176, float(HOLD)) != 1) std::printf("  after '%s'\n", name);
        CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.moving(), 0);
        b.at(1600); b.hb(HOLD, true); b.tick(); CHECK_EQ(b.t.health(b.now).stops & 2u, 0u);
        // done, and it is not looked for without end: a later GUIDED is somebody's choice
        b.got.clear(); b.at(4700); b.hb(GUIDED, true); b.tick(); CHECK_EQ(b.cmds(176, float(HOLD)), 0);
    }
    // refused, and yet it is there: a refusal names only the command
    Bench r; r.engaging(); r.at(1030); r.hb(GUIDED, true); r.at(1040); r.ack(176, 4); r.at(1500); r.hb(GUIDED, true); r.tick(); CHECK_EQ(r.cmds(176, float(HOLD)), 1);
    // one that never left has nothing to undo
    Bench n; n.up(); n.blocked = true; n.at(1010); CHECK(n.t.engage(n.now) == Refuse::OK); n.tick(); n.at(1020); n.hb(MANUAL, true); n.blocked = false; n.at(1500); n.hb(GUIDED, true); n.tick();
    CHECK_EQ(n.cmds(176), 0);
    // nor one that had taken effect: the GUIDED after the person's MANUAL is somebody else's
    Bench s; s.engaging(); s.at(1030); s.hb(GUIDED, true); s.at(1040); s.hb(MANUAL, true); s.got.clear(); s.at(1500); s.hb(GUIDED, true); s.tick(); CHECK_EQ(s.cmds(176), 0);
    Bench a; a.active(); a.at(1100); a.hb(MANUAL, true); a.at(1500); a.hb(GUIDED, true); a.tick(); CHECK_EQ(a.cmds(176), 0);
    // the end of one engage is no reason to undo what follows the next: that one was in force, or it never left
    Bench t; t.engaging(); t.at(1030); t.t.disengage(t.now); t.at(1040); t.hb(HOLD, true); t.at(1050); CHECK(t.t.engage(t.now) == Refuse::OK); t.tick(); t.at(1060); t.ack(176); t.hb(GUIDED, true); t.tick();
    CHECK(t.t.drive() == Drive::ACTIVE); t.at(1100); t.hb(MANUAL, true); t.got.clear(); t.at(1500); t.hb(GUIDED, true); t.tick(); CHECK_EQ(t.cmds(176), 0);
    Bench u; u.engaging(); u.at(1030); u.hb(GUIDED, true); u.at(1040); u.hb(MANUAL, true); CHECK(u.t.release(u.now) == Refuse::OK); u.at(1050); u.hb(HOLD, true); u.blocked = true;
    CHECK(u.t.engage(u.now) == Refuse::OK); u.tick(); u.at(1060); u.hb(MANUAL, true); u.blocked = false; u.got.clear(); u.at(1500); u.hb(GUIDED, true); u.tick(); CHECK_EQ(u.cmds(176), 0);
    // the times are those of the reading: a GUIDED of before ours had left, and one that is handled late
    Bench v; v.engaging(); v.at(1005); v.arrives([&] { v.hb(GUIDED, true); }); v.at(1020); v.tick(); v.at(1030); v.hb(MANUAL, true); v.got.clear(); v.at(1500); v.hb(GUIDED, true); v.tick();
    CHECK_EQ(v.cmds(176, float(HOLD)), 1);
    Bench w; w.engaging(); w.at(1030); w.hb(MANUAL, true); w.got.clear(); w.at(4025); w.arrives([&] { w.hb(GUIDED, true); }); w.at(4035); w.t.poll(w.now); w.tick(); CHECK_EQ(w.cmds(176, float(HOLD)), 1);
}

// ---- 10. a forced disarm never reaches a chair that a person has taken meanwhile ----------------------------------------

namespace {
int forced(const Bench& b) { return b.cmds(400, 21196.0f); }
int withheld(const Bench& b) { int n = 0; for (auto& e : b.evs) n += e.kind == Ev::ACK_TIMEOUT && e.code == 400 && e.text.find("MANUAL") != std::string::npos; return n; }
void run(Bench& b, uint64_t end) { for (uint64_t s = b.now + 10; s <= end; s += 10) { b.at(s); b.tick(); } }
}  // namespace

TEST(a_forced_disarm_is_sent_into_silence_for_10_s_from_the_request) {
    Bench b; b.active(); b.got.clear(); b.at(1060); b.t.estop(b.now); run(b, 3600000 / 10); CHECK_EQ(forced(b), 11);
    uint64_t last = 0; for (auto& g : b.got) if (is_disarm(g, true)) last = g.ms;
    CHECK(last < 1060 + 10000); CHECK_EQ(b.t.health(b.now).stops, 3u); CHECK(b.t.release(b.now) == Refuse::ESTOP);
    // an hour, and then MANUAL: reported, once, and nothing is sent
    b.got.clear(); b.at(3600000); b.hb(MANUAL, true); b.tick(); CHECK_EQ(withheld(b), 1); CHECK_EQ(forced(b), 0);
    for (int i = 0; i < 20; ++i) { run(b, b.now + 500); b.hb(MANUAL, true); }
    CHECK_EQ(forced(b), 0); CHECK_EQ(withheld(b), 1); CHECK_EQ(b.t.health(b.now).stops & 1u, 1u); CHECK(!b.t.estop_confirmed());
    // the person has left the chair to the others: now it goes out, and not into the silence after that heartbeat
    b.at(b.now + 10); b.hb(HOLD, true); CHECK_EQ(forced(b), 1); const uint64_t heard = b.now; run(b, heard + 990); const int n = forced(b); CHECK_EQ(n, 1);
    run(b, heard + 60000); CHECK_EQ(forced(b), n);
    b.at(b.now + 10); b.hb(MANUAL, true); CHECK_EQ(withheld(b), 2); CHECK_EQ(forced(b), n);
    b.at(b.now + 10); b.hb(GUIDED, true); b.tick(); CHECK_EQ(forced(b), n + 1); b.at(b.now + 10); b.hb(HOLD, false); b.tick(); CHECK_EQ(b.t.health(b.now).stops, 0u); CHECK(b.t.estop_confirmed());
}

TEST(one_that_never_left_waits_for_a_heartbeat_after_10_s) {
    for (uint64_t open : {uint64_t(11050), uint64_t(11060)}) for (long part : {0L, 9L}) {
        Bench b; b.active(); b.got.clear(); b.short_left = part; b.at(1060); b.t.estop(b.now); run(b, open - 10); b.short_left = -1; run(b, open);
        CHECK_EQ(forced(b), open == 11050 ? 1 : 0); if (open == 11060) { run(b, 60000); CHECK_EQ(forced(b), 0); CHECK_EQ(b.t.health(b.now).stops, 3u); }
        if (open == 11060) { b.got.clear(); b.at(60010); b.hb(GUIDED, true); CHECK(starts(order(b), "FH")); }
    }
}

TEST(on_a_new_connection_a_forced_disarm_waits_for_the_first_heartbeat) {
    auto start = [](Bench& b) { b.active(); b.at(1060); b.t.estop(b.now); b.at(1500); b.reopen(); b.got.clear(); b.at(1510); b.tick(); CHECK_EQ(forced(b), 0); CHECK(starts(order(b), "HZ")); };
    Bench b; start(b); run(b, 1900); CHECK_EQ(forced(b), 0); b.at(1910); b.hb(GUIDED, true); CHECK_EQ(forced(b), 1);      // it lets it go at once
    run(b, 5000); CHECK_EQ(forced(b), 5);                          // and again: it is within the 10 s, and nobody was in the chair
    Bench c; start(c); c.at(1910); c.hb(MANUAL, true); run(c, 9000); CHECK_EQ(forced(c), 0); CHECK_EQ(withheld(c), 1); CHECK_EQ(c.t.health(c.now).stops & 1u, 1u);
    c.at(9010); c.hb(HOLD, true); CHECK_EQ(forced(c), 1);
    // none comes: not longer than one heartbeat period, for the link may fail in one direction
    Bench d; start(d); run(d, 2500); CHECK_EQ(forced(d), 0); run(d, 2510); CHECK_EQ(forced(d), 1);
    run(d, 60000); CHECK(forced(d) <= 10); uint64_t last = 0; for (auto& g : d.got) if (is_disarm(g, true)) last = g.ms; CHECK(last < 11060);
    // what the old connection said does not let it go
    Bench e; e.active(); e.at(1060); e.t.estop(e.now); e.at(1490); e.arrives([&] { e.hb(GUIDED, true); }); e.reopen(); e.got.clear(); e.at(1510); e.tick(); CHECK_EQ(forced(e), 0);
    // asked for on the connection that is there: at once, although nothing has been heard on it
    Bench f; f.active(); f.at(1060); f.reopen(); f.tick(); f.got.clear(); f.at(1070); f.t.estop(f.now); CHECK(starts(order(f), "FHZ"));
}

TEST(a_link_that_breaks_every_second_does_not_repeat_a_forced_disarm) {
    for (int hears : {0, 1, 2}) {                                  // nothing; MANUAL; GUIDED, each just before the link breaks
        Bench b; b.active(); b.got.clear(); b.at(1060); b.t.estop(b.now); CHECK_EQ(forced(b), 1);          // and again at 1560
        for (uint64_t s = 1070; s <= 61000; s += 10) {
            b.at(s); if (s % 1000 == 0) b.reopen();
            b.tick(); if (hears && s % 1000 == 900) b.hb(hears == 1 ? MANUAL : GUIDED, true);
        }
        if (hears < 2) CHECK_EQ(forced(b), 2); else CHECK(forced(b) >= 58 && forced(b) <= 61);    // a chair that nobody drives, once for each heartbeat
        CHECK_EQ(b.t.health(b.now).stops & 1u, 1u);
    }
    // the device is gone for an hour
    Bench g; g.active(); g.at(1060); g.t.estop(g.now); g.fail = EIO; run(g, 2000); g.at(3600000); g.fail = 0; g.reopen(); g.got.clear(); run(g, 3605000); CHECK_EQ(forced(g), 0);
    g.at(3605010); g.hb(MANUAL, true); run(g, 3620000); CHECK_EQ(forced(g), 0); CHECK_EQ(withheld(g), 1); g.at(3620010); g.hb(GUIDED, true); CHECK_EQ(forced(g), 1);
}

TEST(a_new_estop_after_10_s_is_a_new_request) {
    for (uint64_t again : {uint64_t(11050), uint64_t(11060)}) {
        Bench b; b.active(); b.at(1060); b.t.estop(b.now); run(b, 5000); b.reopen(); run(b, 5010); b.hb(MANUAL, true); run(b, again - 10); b.got.clear();
        b.at(again); b.t.estop(b.now); b.tick(); CHECK_EQ(forced(b), again == 11050 ? 0 : 1); CHECK_EQ(b.count(Ev::ESTOP), again == 11050 ? 1 : 2);
    }
}

CHECK_MAIN()
