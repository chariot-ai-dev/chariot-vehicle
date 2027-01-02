// frame_test: the codecs and the parser against frames made by pymavlink (golden_frames.hh).
#include <random>

#include "mavproto/golden_frames.hh"
#include "mavproto/mav_frame.hh"
#include "test/check.hh"

using namespace mav;

static std::vector<Frame> parse(const std::vector<uint8_t>& b, Parser* keep = nullptr) {
    Parser local; Parser& p = keep ? *keep : local;
    std::vector<Frame> out;
    p.feed(b.data(), b.size(), [&](const Frame& f) { out.push_back(f); });
    return out;
}
template <class M>
static std::vector<uint8_t> enc(const M& m, uint8_t sys = 1, uint8_t comp = 1, uint8_t seq = 0) {
    uint8_t buf[kMaxFrame]; size_t n = encode_msg(sys, comp, seq, m, buf);
    return {buf, buf + n};
}

TEST(crc_extra_table_matches_known_values) {
    CHECK_EQ(int(Heartbeat::CRC_EXTRA), 50);
    CHECK_EQ(int(SysStatus::CRC_EXTRA), 124);
    CHECK_EQ(int(Attitude::CRC_EXTRA), 39);
    CHECK_EQ(int(LocalPositionNed::CRC_EXTRA), 185);
    CHECK_EQ(int(CommandLong::CRC_EXTRA), 152);
    CHECK_EQ(int(CommandAck::CRC_EXTRA), 143);
    CHECK_EQ(int(SetPositionTargetLocalNed::CRC_EXTRA), 143);
    CHECK_EQ(int(EkfStatusReport::CRC_EXTRA), 71);
    CHECK_EQ(int(Statustext::CRC_EXTRA), 83);
    CHECK_EQ(int(RcChannels::CRC_EXTRA), 118);
}

TEST(decode_golden_heartbeat) {
    auto f = parse(golden::heartbeat);
    CHECK_EQ(f.size(), size_t(1));
    Heartbeat hb; CHECK(decode(f[0], hb));
    CHECK_EQ(int(f[0].seq), 7); CHECK_EQ(int(f[0].sysid), 1); CHECK_EQ(int(f[0].compid), 1);
    CHECK_EQ(int(hb.type), 10); CHECK_EQ(int(hb.autopilot), 3); CHECK_EQ(int(hb.base_mode), 0x81);
    CHECK_EQ(hb.custom_mode, 15u); CHECK_EQ(int(hb.system_status), 4); CHECK_EQ(int(hb.mavlink_version), 3);
}

TEST(decode_golden_state_messages) {
    Attitude a; CHECK(decode(parse(golden::attitude).at(0), a));
    CHECK_EQ(a.time_boot_ms, 123456u); CHECK_NEAR(a.roll, 0.01, 1e-6); CHECK_NEAR(a.pitch, -0.02, 1e-6);
    CHECK_NEAR(a.yaw, 1.5, 1e-6); CHECK_NEAR(a.yawspeed, -0.3, 1e-6);
    LocalPositionNed l; CHECK(decode(parse(golden::local_position_ned).at(0), l));
    CHECK_NEAR(l.x, 12.5, 1e-6); CHECK_NEAR(l.y, -3.25, 1e-6); CHECK_NEAR(l.vx, 0.8, 1e-6);
    GlobalPositionInt g; CHECK(decode(parse(golden::global_position_int).at(0), g));
    CHECK_EQ(g.lat, 473977420); CHECK_EQ(g.lon, 85455940); CHECK_EQ(int(g.vy), -6); CHECK_EQ(int(g.hdg), 9000);
    GpsRawInt r; CHECK(decode(parse(golden::gps_raw_int).at(0), r));
    CHECK_EQ(int(r.fix_type), 3); CHECK_EQ(int(r.satellites_visible), 10); CHECK_EQ(int(r.eph), 121);
    SysStatus s; CHECK(decode(parse(golden::sys_status).at(0), s));
    CHECK_EQ(s.onboard_control_sensors_present, 0x1234u); CHECK_EQ(int(s.voltage_battery), 24500);
    CHECK_EQ(int(s.current_battery), 310); CHECK_EQ(int(s.battery_remaining), 77);
    EkfStatusReport e; CHECK(decode(parse(golden::ekf_status_report).at(0), e));
    CHECK_EQ(int(e.flags), 0x33F); CHECK_NEAR(e.pos_horiz_variance, 0.2, 1e-6);
    RcChannels c; CHECK(decode(parse(golden::rc_channels).at(0), c));
    CHECK_EQ(int(c.chancount), 8); CHECK_EQ(int(c.chan1_raw), 1500); CHECK_EQ(int(c.chan3_raw), 1100);
    CHECK_EQ(int(c.rssi), 200);
    CommandAck k; CHECK(decode(parse(golden::command_ack).at(0), k));
    CHECK_EQ(int(k.command), 400); CHECK_EQ(int(k.result), 4);
    Statustext t; CHECK(decode(parse(golden::statustext).at(0), t));
    CHECK_EQ(int(t.severity), 6); CHECK(std::string(t.text.data()) == "EKF3 IMU0 is using GPS");
    BatteryStatus b; CHECK(decode(parse(golden::battery_status).at(0), b));
    CHECK_EQ(int(b.voltages[0]), 24500); CHECK_EQ(int(b.battery_remaining), 77);
    NamedValueInt n; CHECK(decode(parse(golden::named_value_int).at(0), n));
    CHECK_EQ(n.time_boot_ms, 7000u); CHECK_EQ(n.value, -5); CHECK(std::string(n.name.data()) == "STICK");
}

TEST(encode_matches_pymavlink_byte_for_byte) {
    CommandLong c; c.target_system = 1; c.target_component = 1; c.command = 400; c.param1 = 1;
    CHECK(enc(c, 1, 191, 3) == golden::command_long);
    SetPositionTargetLocalNed s; s.target_system = 1; s.target_component = 1; s.coordinate_frame = 8;
    s.type_mask = 0x5C7; s.vx = 0.5f; s.yaw_rate = -0.25f;
    CHECK(enc(s, 1, 191, 4) == golden::set_position_target);
    Heartbeat h; h.type = 10; h.autopilot = 3; h.base_mode = 0x81; h.custom_mode = 15; h.system_status = 4;
    h.mavlink_version = 3;
    CHECK(enc(h, 1, 1, 7) == golden::heartbeat);
}

TEST(truncation_and_zero_extension) {
    CommandLong c; c.target_system = 1; c.target_component = 1; c.command = 400; c.param1 = 1;
    auto b = enc(c);
    CHECK(b[1] < CommandLong::LEN);                 // trailing zeros trimmed
    auto f = parse(b);
    CommandLong d; CHECK(decode(f.at(0), d));
    CHECK_EQ(int(d.command), 400); CHECK_NEAR(d.param1, 1.0, 1e-9); CHECK_NEAR(d.param7, 0.0, 1e-9);
    Heartbeat z;                                     // all zero: one byte stays
    auto zb = enc(z); CHECK_EQ(int(zb[1]), 1);
    Heartbeat zd; zd.type = 9; CHECK(decode(parse(zb).at(0), zd)); CHECK_EQ(int(zd.type), 0);
}

TEST(mavlink1_frame_accepted) {
    auto f = parse(golden::v1_heartbeat);
    CHECK_EQ(f.size(), size_t(1)); CHECK(!f[0].v2);
    Heartbeat hb; CHECK(decode(f[0], hb)); CHECK_EQ(hb.custom_mode, 4u); CHECK_EQ(int(f[0].seq), 9);
}

TEST(split_feed_byte_by_byte) {
    std::vector<uint8_t> all;
    for (auto* g : {&golden::heartbeat, &golden::attitude, &golden::statustext, &golden::rc_channels})
        all.insert(all.end(), g->begin(), g->end());
    Parser p; int n = 0;
    for (uint8_t b : all) p.feed(&b, 1, [&](const Frame&) { ++n; });
    CHECK_EQ(n, 4); CHECK_EQ(p.stats().crc_errors, uint64_t(0)); CHECK_EQ(p.stats().dropped_bytes, uint64_t(0));
}

TEST(corruption_is_rejected_and_parser_resyncs) {
    for (size_t i = 1; i < golden::attitude.size(); ++i) {
        auto bad = golden::attitude; bad[i] ^= 0x40;
        std::vector<uint8_t> s = bad;
        s.insert(s.end(), golden::heartbeat.begin(), golden::heartbeat.end());
        s.insert(s.end(), golden::local_position_ned.begin(), golden::local_position_ned.end());
        // a corrupted length makes the parser wait for that many bytes: the stream goes on
        for (int k = 0; k < 12; ++k) s.insert(s.end(), golden::heartbeat.begin(), golden::heartbeat.end());
        (void)0;
        Parser p; std::vector<uint32_t> ids;
        p.feed(s.data(), s.size(), [&](const Frame& f) { ids.push_back(f.msgid); });
        // the corrupted frame never comes out as an ATTITUDE; the stream is found again after it
        bool lpn = false;
        for (auto id : ids) { CHECK(id != Attitude::ID); lpn |= id == LocalPositionNed::ID; }
        CHECK(lpn);
    }
}

TEST(garbage_between_frames) {
    std::mt19937 rng(7);
    std::vector<uint8_t> s; int sent = 0;
    for (int k = 0; k < 200; ++k) {
        int junk = rng() % 20;
        for (int j = 0; j < junk; ++j) { uint8_t b = rng() & 0xFF; if (b == kStx1 || b == kStx2) b = 0; s.push_back(b); }
        const auto& g = (k % 2) ? golden::attitude : golden::gps_raw_int;
        s.insert(s.end(), g.begin(), g.end()); ++sent;
    }
    Parser p; int n = 0;
    for (size_t i = 0; i < s.size(); i += 37)
        p.feed(s.data() + i, std::min<size_t>(37, s.size() - i), [&](const Frame&) { ++n; });
    CHECK_EQ(n, sent);
}

TEST(random_bytes_never_crash_or_yield_frames_silently) {
    std::mt19937 rng(11); Parser p; uint64_t n = 0;
    std::vector<uint8_t> s(200000);
    for (auto& b : s) b = rng() & 0xFF;
    p.feed(s.data(), s.size(), [&](const Frame&) { ++n; });
    // a false frame needs a dialect id and a matching 16-bit checksum: 200 kB of noise gives ~0
    CHECK(n <= 1);
}

TEST(id_outside_the_dialect_is_noise_and_swallows_nothing) {
    // a false start: id 99999 (not in the dialect) with the longest length, then good frames at once
    std::vector<uint8_t> u = {kStx2, 255, 0, 0, 0, 1, 1, 0x9F, 0x86, 0x01};
    for (int k = 0; k < 3; ++k) u.insert(u.end(), golden::heartbeat.begin(), golden::heartbeat.end());
    Parser p; auto f = parse(u, &p);
    CHECK_EQ(f.size(), size_t(3)); CHECK_EQ(p.stats().unknown, uint64_t(0)); CHECK_EQ(p.stats().dropped_bytes, uint64_t(10));
}

TEST(valid_dialect_message_outside_the_subset_is_verified_and_skipped) {
    // MISSION_CURRENT (42) is in ardupilotmega but not decoded here
    const FrameInfo* mi = lookup_frame(42); CHECK(mi != nullptr); CHECK(lookup(42) == nullptr);
    uint8_t pl[2] = {5, 0}, out[kMaxFrame];
    size_t n = encode(1, 1, 0, 42, mi->crc_extra, pl, 2, out);
    std::vector<uint8_t> b(out, out + n);
    b.insert(b.end(), golden::heartbeat.begin(), golden::heartbeat.end());
    Parser p; auto f = parse(b, &p);
    CHECK_EQ(f.size(), size_t(1)); CHECK_EQ(p.stats().unknown, uint64_t(1)); CHECK_EQ(p.stats().crc_errors, uint64_t(0));
    b[11] ^= 1;                                         // corrupt it: now a checksum error, not "unknown"
    Parser q; auto g = parse(b, &q);
    CHECK_EQ(g.size(), size_t(1)); CHECK_EQ(q.stats().unknown, uint64_t(0)); CHECK(q.stats().crc_errors >= 1);
}

TEST(dialect_table_is_sorted_and_contains_the_subset) {
    for (size_t i = 1; i < sizeof(kAll) / sizeof(kAll[0]); ++i) CHECK(kAll[i - 1].id < kAll[i].id);
    for (const auto& m : kMsgs) {
        const FrameInfo* a = lookup_frame(m.id);
        CHECK(a && a->crc_extra == m.crc_extra && a->len == m.len && a->min_len == m.min_len);
    }
    CHECK(lookup_frame(0xFFFFFF) == nullptr);
}

TEST(signed_frame_split_across_feeds) {
    Heartbeat h; h.type = 10; uint8_t pl[9]; h.pack(pl);
    std::vector<uint8_t> b = {kStx2, 9, 0x01, 0, 5, 1, 1, 0, 0, 0}; b.insert(b.end(), pl, pl + 9);
    uint16_t crc = crc_acc(Heartbeat::CRC_EXTRA, crc_x25(b.data() + 1, b.size() - 1));
    b.push_back(crc & 0xFF); b.push_back(crc >> 8);
    for (int i = 0; i < 13; ++i) b.push_back(uint8_t(i));
    Parser p; int n = 0;
    for (size_t i = 0; i < b.size(); i += 5) p.feed(b.data() + i, std::min<size_t>(5, b.size() - i), [&](const Frame&) { ++n; });
    CHECK_EQ(n, 1);
}

TEST(known_id_longer_than_its_message_is_rejected) {
    Heartbeat h; uint8_t pl[20] = {}; h.pack(pl);
    std::vector<uint8_t> b = {kStx2, 20, 0, 0, 0, 1, 1, 0, 0, 0}; b.insert(b.end(), pl, pl + 20);
    uint16_t crc = crc_acc(Heartbeat::CRC_EXTRA, crc_x25(b.data() + 1, b.size() - 1));
    b.push_back(crc & 0xFF); b.push_back(crc >> 8);
    Parser p; CHECK(parse(b, &p).empty()); CHECK(p.stats().dropped_bytes >= 1);
}

TEST(v1_frame_with_a_wrong_length_is_rejected) {
    auto b = golden::v1_heartbeat; b[1] = 8;            // HEARTBEAT is 9 in MAVLink 1
    Parser p; CHECK(parse(b, &p).empty());
}


TEST(signed_frame_signature_skipped) {
    Heartbeat h; h.type = 10; h.custom_mode = 4;
    uint8_t p[9]; h.pack(p);
    std::vector<uint8_t> b = {kStx2, 9, 0x01, 0, 5, 1, 1, 0, 0, 0};
    b.insert(b.end(), p, p + 9);
    uint16_t crc = crc_acc(Heartbeat::CRC_EXTRA, crc_x25(b.data() + 1, b.size() - 1));
    b.push_back(crc & 0xFF); b.push_back(crc >> 8);
    for (int i = 0; i < 13; ++i) b.push_back(0xFD);      // a signature full of start bytes
    b.insert(b.end(), golden::attitude.begin(), golden::attitude.end());
    auto f = parse(b);
    CHECK_EQ(f.size(), size_t(2)); CHECK_EQ(f.at(1).msgid, uint32_t(Attitude::ID));
}

TEST(unknown_incompat_flag_dropped) {
    auto b = golden::heartbeat; b[2] = 0x02;
    b.insert(b.end(), golden::attitude.begin(), golden::attitude.end());
    auto f = parse(b);
    CHECK_EQ(f.size(), size_t(1)); CHECK_EQ(f.at(0).msgid, uint32_t(Attitude::ID));
}

TEST(sequence_gaps_counted) {
    Heartbeat h; h.type = 10;
    auto run = [&](std::initializer_list<int> seqs) { Parser p; for (int s : seqs) { auto b = enc(h, 1, 1, uint8_t(s)); p.feed(b.data(), b.size(), [](const Frame&) {}); } return p.stats(); };
    ParserStats s = run({0, 1, 2, 5, 6}); CHECK_EQ(s.seq_gaps, uint64_t(2));
    s = run({254, 255, 0, 1, 3}); CHECK_EQ(s.seq_gaps, uint64_t(1));                             // the wrap is no gap
    s = run({7, 7, 7, 8}); CHECK_EQ(s.seq_gaps, uint64_t(0)); CHECK_EQ(s.seq_repeats, uint64_t(2));
    s = run({7, 9, 8, 10}); CHECK_EQ(s.seq_gaps, uint64_t(1)); CHECK_EQ(s.seq_late, uint64_t(1)); CHECK_EQ(s.seq_restarts, uint64_t(0));
    s = run({100, 101, 0, 1, 2, 4}); CHECK_EQ(s.seq_gaps, uint64_t(1)); CHECK_EQ(s.seq_restarts, uint64_t(1));
}

TEST(the_sequence_is_the_expected_sources) {
    Heartbeat h; h.type = 10; Parser p, q; p.expect(1, 1);
    auto both = [&](uint8_t sys, uint8_t seq) { auto b = enc(h, sys, 1, seq); p.feed(b.data(), b.size(), [](const Frame&) {}); q.feed(b.data(), b.size(), [](const Frame&) {}); };
    both(2, 0); both(1, 1); both(1, 5); CHECK_EQ(p.stats().seq_gaps, uint64_t(3)); CHECK_EQ(q.stats().seq_gaps, uint64_t(0));      // else the first one heard
    p.reset(); both(2, 7); both(1, 100); both(1, 102); CHECK_EQ(p.stats().seq_gaps, uint64_t(4));                                // a new connection
}

TEST(an_empty_payload_is_no_mavlink_2_frame) {
    std::vector<uint8_t> b = {kStx2, 0, 0, 0, 5, 1, 1, uint8_t(Attitude::ID), 0, 0};
    const uint16_t crc = crc_acc(Attitude::CRC_EXTRA, crc_x25(b.data() + 1, b.size() - 1)); b.push_back(crc & 0xFF); b.push_back(crc >> 8);
    b.insert(b.end(), golden::attitude.begin(), golden::attitude.end());
    CHECK_EQ(parse(b).size(), size_t(1));
}

TEST(a_frame_that_never_ends_can_be_given_up) {
    Parser p; Heartbeat h; h.type = 10; int n = 0; auto on = [&](const Frame&) { ++n; };
    std::vector<uint8_t> b = {kStx2, 50, 0, 0, 0, 1, 1, uint8_t(Statustext::ID), 0, 0};         // a header and nothing after it
    const auto g = enc(h, 1, 1, 1); b.insert(b.end(), g.begin(), g.end());
    p.feed(b.data(), b.size(), on); CHECK_EQ(n, 0); CHECK_EQ(p.pending(), b.size()); CHECK_EQ(p.head(), uint64_t(0));
    p.give_up(on); CHECK_EQ(n, 1); CHECK_EQ(p.pending(), size_t(0)); CHECK_EQ(p.head(), uint64_t(b.size())); CHECK_EQ(p.frame_end(), uint64_t(b.size()));
    p.give_up(on); CHECK_EQ(n, 1); CHECK_EQ(p.head(), uint64_t(b.size()));
}

TEST(pack_unpack_roundtrip_all_fields) {
    RcChannels c; c.time_boot_ms = 77; c.chancount = 18; c.chan18_raw = 1999; c.rssi = 3;
    uint8_t p[255] = {}; c.pack(p); auto d = RcChannels::unpack(p);
    CHECK_EQ(int(d.chan18_raw), 1999); CHECK_EQ(int(d.chancount), 18); CHECK_EQ(d.time_boot_ms, 77u);
    for (const auto& m : kMsgs) { CHECK(m.len >= m.min_len); CHECK(lookup(m.id) == &m); }
    CHECK(lookup(123456) == nullptr);
}

CHECK_MAIN()
