// stop_test: who has the chair, and what still leaves the connector after a stop (on bench.hh).
#include "mavcore/bench.hh"

// ---- 1. a stop beats old motion -----------------------------------------------------------------------

TEST(estop_after_a_blocked_channel_is_the_first_thing_that_leaves) {
    for (uint64_t last : {uint64_t(1350), uint64_t(2600), uint64_t(6000)}) {
        Bench b; b.active(); b.drive_blocked(last);
        b.at(last + 50); b.t.estop(b.now); b.tick();
        b.blocked = false; b.c.transport.flush(b.now);
        CHECK(b.got.size() >= 3);
        if (b.got.size() < 3) continue;
        CHECK(is_disarm(b.got[0], true)); CHECK(is_hold(b.got[1]));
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
        b.blocked = false; b.c.transport.flush(b.now);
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
        if (n == "disarm") CHECK(is_disarm(b.got[0], false) || is_hold(b.got[0]));
    }
}

TEST(a_channel_that_opens_again_gets_one_current_setpoint) {
    Bench b; b.active(); b.drive_blocked(2600);
    b.at(2610); b.tick();
    b.blocked = false; b.c.transport.flush(b.now);
    CHECK(b.sps().size() <= 1);                                    // not the 31 of the last 1.5 s
}

TEST(a_setpoint_expires_in_the_queue) {
    for (uint64_t late : {uint64_t(1605), uint64_t(1900)}) {       // the control thread hung: nobody renewed or withdrew it
        Bench b; b.active(); b.drive_blocked(1500);
        b.blocked = false; b.c.transport.flush(late);
        CHECK_EQ(b.sps().size(), size_t(0));
    }
}

TEST(a_half_sent_setpoint_is_not_valid_after_a_stop) {
    for (long cut : {1L, 10L, 40L, 64L}) {
        Bench b; b.active();
        b.at(1100); b.short_left = cut; b.good(GUIDED); b.cmd(0.5f, 2); b.tick();       // `cut` bytes of it leave
        b.at(1150); b.t.estop(b.now); b.tick();
        b.short_left = -1; b.c.transport.flush(b.now);
        CHECK_EQ(b.moving(), 0);
        CHECK(!b.got.empty() && is_disarm(b.got[0], true));        // and the frames after it are whole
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
    b.blocked = false; b.c.transport.flush(1325);                  // 25 ms old, its command 305 ms
    CHECK_EQ(b.sps().size(), n);
}

TEST(short_writes_and_a_blocked_queue_keep_frames_whole) {
    Bench b; b.active();
    for (uint64_t s = 1060; s <= 3000; s += 10) {
        b.at(s); b.short_left = (s / 10) % 7 ? 9 : 0;              // 9 bytes at most per tick: slower than we produce
        if (s % 50 == 0) { b.good(GUIDED); b.cmd(0.5f, uint32_t(s)); }
        b.tick();
    }
    b.t.estop(b.now); b.tick(); b.short_left = -1;
    const size_t n = b.got.size(); b.c.transport.flush(b.now);
    CHECK(b.got.size() > n && is_disarm(b.got[n], true));
    CHECK(b.sps().size() > 0);
    CHECK_EQ(b.rx.stats().seq_gaps, b.c.transport.withdrawn());    // what did not arrive whole is what we withdrew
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
    b.blocked = false; b.got.clear(); b.c.transport.flush(b.now);
    CHECK_EQ(b.cmds(176, float(GUIDED)), 0);
    Bench d; d.up(false); d.blocked = true;
    d.at(1010); CHECK(d.t.arm(d.now) == Refuse::OK); d.tick();
    d.at(1020); d.t.disarm(d.now); d.tick();
    d.blocked = false; d.got.clear(); d.c.transport.flush(d.now);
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
    CHECK_EQ(b.sps().size(), size_t(0)); CHECK(b.t.drive() == Drive::IDLE); CHECK(b.t.link() == Link::DOWN);
    // the autopilot is still in GUIDED: HOLD, and driving needs a new engage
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
    CHECK_EQ(b.sps().size(), size_t(0)); CHECK(b.t.drive() == Drive::IDLE);
}

TEST(bytes_requests_and_samples_of_the_old_connection_are_gone) {
    Bench b; b.up();
    {   // half a frame and a whole one of the old connection are still unread
        uint8_t f[mav::kMaxFrame]; mav::Statustext s; for (size_t i = 0; i < 50; ++i) s.text[i] = 'x';
        mav::encode_msg(1, 1, 0, s, f); b.batch.assign(f, f + 10); b.batching = true; b.deposit(); b.batching = false; }
    b.at(1010); CHECK(b.t.disarm(b.now) == Refuse::OK);            // unanswered when the channel goes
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
    CHECK_EQ(b.cmds(400), 0);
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
    CHECK_EQ(b.cmds(176, float(HOLD)), 1); CHECK_EQ(b.cmds(400), 0);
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

TEST(engage_after_disarm_needs_a_heartbeat_that_shows_armed) {
    Bench b; b.up(); b.at(1010); b.t.disarm(b.now); b.tick();
    CHECK(b.t.engage(b.now) == Refuse::NOT_ARMED);
    b.at(1020); b.ack(400); CHECK(b.t.engage(b.now) == Refuse::NOT_ARMED);
    b.at(1100); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::OK);       // it did stay armed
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
    b.at(1080); b.hb(HOLD, true); CHECK(b.t.engage(b.now) == Refuse::BUSY);
    CHECK(b.t.release(b.now) == Refuse::OK); CHECK(b.t.engage(b.now) == Refuse::OK);
    Bench d; d.active(); d.at(1060); d.rc(1800); d.tick(); d.reopen(); d.at(1070); d.tick();
    CHECK(d.t.drive() == Drive::YIELDED);                          // nor does a new connection
}

TEST(the_zeros_after_a_stop_do_not_depend_on_commands) {
    Bench b; b.active(); b.at(1060); b.t.disengage(b.now); b.tick(); b.cmd(0.5f, 2);    // the publisher's last one
    b.got.clear();
    for (; b.now < 2000;) { b.at(b.now + 10); if (b.now % 50 == 0) b.good(HOLD); b.tick(); }
    CHECK(b.sps().size() >= 17); CHECK_EQ(b.moving(), 0);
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

CHECK_MAIN()
