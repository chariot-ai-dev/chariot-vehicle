// MavCtrl: the MAVLink terminator as a Theia node. The rules are mavcore::Terminator's (unit-tested
// without Theia, and against ArduRover SITL); this file maps them to the ports of system/vehicle/package.art.
#include "lib/MavCtrl.hh"

#include <cstdio>
#include <cstring>
#include <ctime>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "chair/convert.hh"
#include "impl/mav_hub.hh"
#include "impl/mav_map.hh"
#include "mavcore/odom_sample.hh"
#include "mavcore/params.hh"

namespace ara::vehicle {

namespace {

constexpr uint32_t kTickMs = 10;

uint64_t now_ms() { return steady_ms(); }
// What the reader has deposited comes before whatever woke us: a request or a command is judged by the
// newest state, and a takeover that waits in the buffer counts first.
void catch_up(mavcore::Terminator& t) { MavHub::instance().link.service(t, false); }
uint64_t wall_ns() {
    timespec ts{}; clock_gettime(CLOCK_REALTIME, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}
}  // namespace

void MavCtrl::init(MavCtrlState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    mavcore::Config c;
    float hz = 10;
    mavcore::read_params(cfg, c, hz);
    c.timesync = true;
    s.odom = std::make_unique<mavcore::Odometry>(uint32_t(now_ms()));      // later than every number this chair has used since its start
    s.state_period_ms = static_cast<uint32_t>(1000.0f / hz);
    const std::string wrong = mavcore::config_error(c);
    if (!wrong.empty())
        std::fprintf(stderr, "[%s] parameter %s: it will not arm, engage or leave HOLD\n", kNodeName, wrong.c_str());

    auto& hub = MavHub::instance();
    s.term = std::make_unique<mavcore::Terminator>(
        c, hub.link.channel(),
        [this](const mavcore::Event& e) {
            const MavEvent m = event_message(e, now_ms());
            broadcast_event_out_event(m);
            if (e.kind != mavcore::Ev::ACK)
                std::fprintf(stderr, "[%s] %s code=%u value=%d %s\n", kNodeName, m.name, e.code, e.value, m.text);
        });

    pg_join<MavDriveCmd>();
    pg_join<AckermannCmd>();
    pg_join<MavRequestCast>();
    {
        std::lock_guard<std::mutex> t(hub.term_mu);
        hub.term = s.term.get();
        std::lock_guard<std::mutex> l(hub.mu);
        hub.emitter = this;
    }
    std::fprintf(stderr, "[%s] up: sysid %u compid %u v_max %.2f omega_max %.2f\n", kNodeName,
                 unsigned(c.sysid), unsigned(c.compid), double(c.v_max), double(c.omega_max));
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void MavCtrl::handle_info(const char* info, MavCtrlState& s) {
    if (!info || !s.term) return;
    auto& hub = MavHub::instance();
    std::lock_guard<std::mutex> one(hub.term_mu);
    if (!hub.term) return;                    // the connector has ended (MavLink::do_stop): no further tick
    const bool tick = std::strcmp(info, "tick") == 0;
    if (!tick && std::strcmp(info, "rx") != 0) return;

    auto& t = *s.term;
    hub.link.service(t, tick);                // the received bytes, whichever message woke us; then the timers
    if (!tick) return;
    const uint64_t now = now_ms();

    // EgoState: one per new position sample, only while the EKF has a position
    const mavcore::Ego e = t.ego(now);
    if (e.valid && (!s.have_last_pos || e.boot_ms != s.last_pos_boot_ms)) {
        s.have_last_pos = true; s.last_pos_boot_ms = e.boot_ms;
        broadcast_ego_out_state(ego_message(e, s.ego_tick++, wall_ns()));
        chair::PoseAt pose;                   // none while the controller's clock is not known: nobody can join an undated pose
        if (s.odom->add(mavcore::odom_sample(t, e, now), pose)) broadcast_pose_out_pose(chair::to(pose));
    }

    chair::Stick stick;                       // what the hand does, with every report; and that nothing is heard
    if (s.stick.due(t, now, stick)) broadcast_stick_out_stick(chair::to(stick, ++s.stick_seq));

    if (const char* line = s.stands.due(t.link() == mavcore::Link::UP, t.stands().told(), now)) std::fprintf(stderr, "[%s] %s\n", kNodeName, line);

    if (now - s.last_state_ms >= s.state_period_ms) {
        s.last_state_ms = now;
        broadcast_state_out_state(state_message(t, now));
    }

    const int link = static_cast<int>(t.link()), drive = static_cast<int>(t.drive());
    if (now - s.last_health_ms >= 500 || link != s.last_link || drive != s.last_drive) {
        s.last_health_ms = now; s.last_link = link; s.last_drive = drive;
        broadcast_health_out_health(health_message(t.health(now), hub.link.transport, hub.link.rx_overflow(),
                                                   hub.reopens.load(), now));
    }

    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void MavCtrl::handle_cast(const MavDriveCmd& msg, MavCtrlState& s) {
    std::lock_guard<std::mutex> one(MavHub::instance().term_mu);
    if (!s.term || !MavHub::instance().term) return;
    catch_up(*s.term);
    s.term->set_cmd(mavcore::TwistCmd{msg.v, msg.omega, msg.ts_ms, msg.seq}, now_ms());
}

void MavCtrl::handle_cast(const AckermannCmd& msg, MavCtrlState& s) {
    std::lock_guard<std::mutex> one(MavHub::instance().term_mu);
    if (!s.term || !MavHub::instance().term) return;
    catch_up(*s.term);
    s.term->set_cmd(mavcore::SteerCmd{msg.speed, msg.steer, msg.path, msg.ts_ms, msg.tick}, now_ms());
}

namespace {
mavcore::Refuse apply(mavcore::Terminator& t, int kind, uint32_t mode) {
    catch_up(t);
    const uint64_t now = now_ms();
    switch (kind) {
        case 0: return mavcore::Refuse::OK;                      // STATUS
        case 1: return t.set_mode(mode, now);                    // SET_MODE
        case 2: return t.arm(now);                               // ARM
        case 3: return t.disarm(now);                            // DISARM
        case 4: return t.engage(now);                            // ENGAGE
        case 5: t.disengage(now); return mavcore::Refuse::OK;    // DISENGAGE
        case 6: t.estop(now); return mavcore::Refuse::OK;        // ESTOP
        case 7: return t.release(now);                           // RELEASE
        default: return mavcore::Refuse::UNKNOWN_REQUEST;
    }
}
}  // namespace

void MavCtrl::handle_cast(const MavRequestCast& req, MavCtrlState& s) {
    std::lock_guard<std::mutex> one(MavHub::instance().term_mu);
    if (!s.term || !MavHub::instance().term) return;
    const mavcore::Refuse why = apply(*s.term, static_cast<int>(req.kind), req.mode);
    MavEvent m{};
    m.ts_ms = now_ms();
    m.kind = static_cast<decltype(m.kind)>(static_cast<int>(mavcore::Ev::REPLY));
    put(m.name, mavcore::to_string(why));
    m.code = static_cast<uint32_t>(req.kind); m.value = static_cast<int32_t>(why);
    put(m.text, req.source);
    broadcast_event_out_event(m);
    if (static_cast<int>(req.kind) != 0)
        std::fprintf(stderr, "[%s] request %d mode %u from '%s' (feed) -> %s\n", kNodeName,
                     static_cast<int>(req.kind), req.mode, req.source, m.name);
}

MavReply MavCtrl::handle_call(const MavRequest& req, MavCtrlState& s) {
    std::lock_guard<std::mutex> one(MavHub::instance().term_mu);
    if (!s.term || !MavHub::instance().term) {
        MavReply r{}; r.refuse = static_cast<decltype(r.refuse)>(static_cast<int>(mavcore::Refuse::LINK));
        put(r.reason, "LINK"); r.mode = 0xFFFFFFFFu; return r;
    }
    const MavReply r = reply_message(apply(*s.term, static_cast<int>(req.kind), req.mode), *s.term);
    if (static_cast<int>(req.kind) != 0)
        std::fprintf(stderr, "[%s] request %d mode %u from '%s' -> %s\n", kNodeName, static_cast<int>(req.kind),
                     req.mode, req.source, r.reason);
    return r;
}

}  // namespace ara::vehicle
