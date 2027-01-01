// signals.hh: the rules of the chair's lamps and sounds (README.md). No Theia, no I/O and no clock: whoever calls says
// what time it is, in ms. tick() allocates nothing. One thread. The same code runs in the service (ChairSignals) and,
// through signals_c.h, in the simulators.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace signals {

enum class Turn { None = 0, Left = 1, Right = 2 };                    // the numbers of system.signals
enum class Sound { None = 0, Chime = 1, Horn = 2, Back = 3 };
enum class Light { Auto = 0, Off = 1, On = 2 };
enum class Source { None = 0, Person = 1, Drive = 2 };
enum class Link { Unknown, Ok, Lost };                                // to the controller. Unknown: has not been up yet

constexpr uint32_t kValidMs = 1000, kValidMaxMs = 2000;               // the contract's, no parameters

struct Params {
    double blink_hz      = 1.5;
    double blinks_min    = 3;
    double stop_decel    = 0.3;    // m/s2
    double stop_hold_ms  = 500;
    double slope_ms      = 500;    // the speed is judged over this time: a single value is noise
    double move_mps      = 0.03;   // faster is moving; below half of it, it stands again
    double motion_ms     = 1000;   // no report for so long: the speed is unknown, or the link lost
    double chime_after_ms = 2000;
    double chime_again_ms = 4000;
    double chime_max     = 3;
    double place_m       = 1.0;
    double chime_ms      = 800;    // how long a sound takes: no other one of lower rank begins before it is over
    double horn_ms       = 400;
    double horn_gap_ms   = 1000;
    double beep_ms       = 200;
    double beep_every_ms = 1000;

    struct Row { const char* name; double Params::*value; double lo, hi; };
    static constexpr size_t kRows = 16;
    static const Row* rows() {
        static constexpr Row r[kRows] = {
            {"blink_hz", &Params::blink_hz, 1, 2},                    {"blinks_min", &Params::blinks_min, 1, 10},
            {"stop_decel", &Params::stop_decel, 0.1, 3},              {"stop_hold_ms", &Params::stop_hold_ms, 0, 3000},
            {"slope_ms", &Params::slope_ms, 200, 1000},               {"move_mps", &Params::move_mps, 0.01, 0.3},
            {"motion_ms", &Params::motion_ms, 600, 5000},             {"chime_after_ms", &Params::chime_after_ms, 500, 30000},
            {"chime_again_ms", &Params::chime_again_ms, 2000, 60000}, {"chime_max", &Params::chime_max, 0, 10},
            {"place_m", &Params::place_m, 0.2, 10},                   {"chime_ms", &Params::chime_ms, 100, 1500},
            {"horn_ms", &Params::horn_ms, 100, 1000},                 {"horn_gap_ms", &Params::horn_gap_ms, 1000, 10000},
            {"beep_ms", &Params::beep_ms, 50, 400},                   {"beep_every_ms", &Params::beep_every_ms, 500, 5000},
        };
        return r;
    }
    // false: no such parameter, or out of its range (NaN is). Then nothing changes.
    bool set(const char* name, double v) {
        for (size_t i = 0; name && i < kRows; ++i) {
            const Row& r = rows()[i];
            if (std::strcmp(r.name, name) != 0) continue;
            if (!(v >= r.lo && v <= r.hi)) return false;
            const bool whole = std::strstr(name, "_ms") || r.value == &Params::blinks_min || r.value == &Params::chime_max;
            this->*r.value = whole ? std::round(v) : v;
            return true;
        }
        return false;
    }
};

struct Request {                                // what one source wants (system.signals SignalRequest)
    uint64_t ts_ms = 0;
    Source source = Source::None;
    Turn turn = Turn::None;
    bool waits = false, fault = false, dark = false, reverses = false;
    Light light = Light::Auto;
    uint32_t horn_seq = 0, valid_ms = 0;
};

struct Motion {                                 // what the chair does, from its controller
    uint64_t ts_ms = 0;                         // of v, x, y. 0: never heard of
    double v = 0, x = 0, y = 0;                 // m/s, + forward; m
    bool armed = false;
    bool holds = false;                         // the controller says that it stands or brakes: counts while v is unknown
    Link link = Link::Unknown;
};

struct State {                                  // what is shown and heard (system.signals SignalState)
    uint64_t ts_ms = 0;
    uint32_t seq = 0;
    bool left = false, right = false, stop = false, tail = false, back = false;
    Sound sound = Sound::None;
    uint32_t sound_seq = 0, period_ms = 0, on_ms = 0, phase_ms = 0;
    char why[48] = {};
};

// The link to the controller, from what the connector says (MavLinkState in MavState and MavHealth) and from its silence.
class LinkWatch {
public:
    enum { Down = 0, Sync = 1, Up = 2, Stale = 3 };                   // MavLinkState
    void heard(int mav_link, uint64_t now) {
        at_ = now; heard_ = true;
        if (mav_link == Up) { was_up_ = true; link_ = Link::Ok; }
        else if (mav_link == Stale) { was_up_ = true; link_ = Link::Lost; }
        else link_ = was_up_ ? Link::Lost : Link::Unknown;            // DOWN or SYNC: lost only if it was there before
    }
    Link at(uint64_t now, double silent_ms) const {
        if (!heard_ || now < at_ || double(now - at_) < silent_ms) return link_;
        return was_up_ ? Link::Lost : Link::Unknown;
    }
private:
    uint64_t at_ = 0;
    bool heard_ = false, was_up_ = false;
    Link link_ = Link::Unknown;
};

// The last speeds: their mean and their slope (least squares), so that noise of a few cm/s is neither.
class SpeedTrack {
public:
    void clear() { n_ = 0; }
    void add(uint64_t ts, double v, double window_ms, double gap_ms) {
        if (n_ && (ts < t_[n_ - 1] || double(ts - t_[n_ - 1]) >= gap_ms)) n_ = 0;       // another time, or a hole
        if (n_ && double(ts - t_[n_ - 1]) * double(kMax - 1) < window_ms) return;       // more than are needed
        size_t drop = 0;
        while (drop < n_ && double(ts - t_[drop]) > window_ms) ++drop;
        if (n_ - drop == kMax) ++drop;
        std::copy(t_ + drop, t_ + n_, t_); std::copy(v_ + drop, v_ + n_, v_);
        n_ -= drop;
        t_[n_] = ts; v_[n_] = v; ++n_;
    }
    double mean() const {
        double s = 0;
        for (size_t i = 0; i < n_; ++i) s += v_[i];
        return n_ ? s / double(n_) : 0;
    }
    // m/s2. 0 as long as the speeds span less than most of the window: too few of them are noise
    double slope(double window_ms) const {
        if (n_ < 3 || double(t_[n_ - 1] - t_[0]) < 0.8 * window_ms) return 0;
        double tm = 0, a = 0, b = 0;
        for (size_t i = 0; i < n_; ++i) tm += double(t_[i] - t_[0]) * 1e-3;
        tm /= double(n_);
        const double vm = mean();
        for (size_t i = 0; i < n_; ++i) {
            const double t = double(t_[i] - t_[0]) * 1e-3 - tm;
            a += t * (v_[i] - vm); b += t * t;
        }
        return b > 0 ? a / b : 0;
    }
private:
    static constexpr size_t kMax = 64;
    uint64_t t_[kMax] = {};
    double v_[kMax] = {};
    size_t n_ = 0;
};

class Signals {
public:
    Signals() = default;
    explicit Signals(const Params& p) : p_(p) {}
    Params& params() { return p_; }

    // The person's horn_seq before anything was received. Without it the first number heard is no press: a service that
    // starts again must not sound the horn for a press of the past.
    void horn_from(uint32_t seq) { horn_known_ = true; horn_seq_ = seq; }

    void request(const Request& in, uint64_t now) {
        clock(now);
        if (in.source != Source::Person && in.source != Source::Drive) return;
        Request r = in;
        if (r.turn != Turn::Left && r.turn != Turn::Right) r.turn = Turn::None;
        if (r.light != Light::On && r.light != Light::Off) r.light = Light::Auto;
        r.ts_ms = std::min(r.ts_ms, now);                             // not made in the future: it cannot last longer
        r.valid_ms = r.valid_ms == 0 ? kValidMs : std::min(r.valid_ms, kValidMaxMs);
        const bool live = now - r.ts_ms < r.valid_ms;
        if (r.source == Source::Person) {
            // 0 is the number before the first press, except after the largest one
            const bool pressed = horn_known_ && r.horn_seq != horn_seq_ && (r.horn_seq != 0 || horn_seq_ == 0xFFFFFFFFu);
            if (pressed && live) horn_pressed_ = true;
            horn_from(r.horn_seq);
        }
        if (live) req_[r.source == Source::Person ? 0 : 1] = r;       // one that came too late is not wanted any more
    }

    void motion(const Motion& m) {
        motion_.armed = m.armed; motion_.holds = m.holds; motion_.link = m.link;
        if (m.ts_ms == 0 || m.ts_ms == motion_.ts_ms || !std::isfinite(m.v)) return;    // no report, or the same one
        motion_.ts_ms = m.ts_ms; motion_.v = m.v; motion_.x = m.x; motion_.y = m.y;
        track_.add(m.ts_ms, m.v, p_.slope_ms, p_.motion_ms);
        const double mean = track_.mean(), fast = std::fabs(mean);
        if (fast > p_.move_mps) moving_ = true; else if (fast < p_.move_mps / 2) moving_ = false;
        backwards_ = moving_ && mean < 0;
        const double slope = track_.slope(p_.slope_ms) * (mean < 0 ? -1 : 1);           // of the speed without its sign
        if (moving_ && slope < -p_.stop_decel) { slowed_ = true; slowed_ms_ = m.ts_ms; }
    }

    // The state at `now`. True: something else is shown or heard than at the last tick.
    bool tick(uint64_t now, State& out) {
        clock(now);
        for (Request& r : req_)
            if (r.source != Source::None && now - r.ts_ms >= r.valid_ms) r = Request();
        const Request &person = req_[0], &drive = req_[1];

        // what the chair does
        const bool fresh = motion_.ts_ms && double(now > motion_.ts_ms ? now - motion_.ts_ms : motion_.ts_ms - now) < p_.motion_ms;
        const bool moves = fresh && moving_, stands = fresh && !moving_;

        State s;
        s.ts_ms = now;

        // blinkers. An unknown speed is no fault: indoors the chair has no position, and so no EgoState
        const bool fault = person.fault || drive.fault, lost = motion_.link == Link::Lost;
        const Request& turner = person.turn != Turn::None ? person : drive;
        const unsigned want = fault || lost ? 3u : unsigned(turner.turn);
        blink(want, now);
        s.left = sides_ & 1; s.right = sides_ & 2;
        s.period_ms = period(); s.on_ms = s.period_ms / 2;
        s.phase_ms = sides_ ? uint32_t((now - blink_ms_) % s.period_ms) : 0;

        // stop lamp
        const bool slows = fresh && slowed_ && (now < slowed_ms_ || double(now - slowed_ms_) <= p_.stop_hold_ms);
        const bool holds = !fresh && motion_.holds && motion_.link == Link::Ok;         // without a speed: the controller's word
        s.stop = slows || (motion_.armed && (stands || holds));

        // tail light
        const Light light = person.light != Light::Auto ? person.light : drive.light;
        s.tail = light == Light::On || (light == Light::Auto && (person.dark || drive.dark));
        s.back = person.reverses || drive.reverses || (fresh && backwards_);

        sounds(now, (person.waits || drive.waits) && !moves, moves, s.back);
        s.sound = sound_; s.sound_seq = sound_seq_;

        explain(s, sides_ != want ? "ends" : fault ? "fault" : lost ? "link lost"
                   : &turner == &person ? "person" : "drive", slows ? "slows" : stands ? "stands" : "holds");
        s.seq = ++seq_;
        const bool changed = !ticked_ || s.left != last_.left || s.right != last_.right || s.stop != last_.stop ||
            s.tail != last_.tail || s.back != last_.back || s.sound != last_.sound ||
            s.sound_seq != last_.sound_seq || s.period_ms != last_.period_ms || blink_ms_ != last_blink_ms_ ||
            std::strcmp(s.why, last_.why) != 0;
        ticked_ = true; last_ = s; last_blink_ms_ = blink_ms_;
        out = s;
        return changed;
    }

private:
    uint32_t period() const { return uint32_t(std::lround(1000.0 / p_.blink_hz)); }

    // Time went back: a simulation began again. What was timed by the old clock is gone; the numbers go on, so that
    // nobody takes the next sound for the last one, or an old press for a new one.
    void clock(uint64_t now) {
        if (now < now_) {
            req_[0] = req_[1] = Request();
            if (motion_.ts_ms > now) { motion_.ts_ms = 0; track_.clear(); moving_ = backwards_ = slowed_ = false; }
            if (slowed_ms_ > now) slowed_ = false;
            sides_ = 0; ending_ = false; sound_ = Sound::None;
            waiting_ = chimed_ = horned_ = horn_pressed_ = beeping_ = placed_ = false; chimes_ = 0;
        }
        now_ = now;
    }

    // All lamps in step: one beginning, one period. A wish that is over still gets its three blinks, and always a whole
    // one; the other side, or both, begins at once.
    void blink(unsigned want, uint64_t now) {
        auto begin = [&] { sides_ = want; blink_ms_ = now; ending_ = false; };
        if (want == sides_) { ending_ = false; return; }
        if (sides_ == 0 || want == 3 || (want != 0 && sides_ != 3)) return begin();
        if (!ending_) {
            const uint64_t n = (now - blink_ms_ + period() - 1) / period();
            ending_ = true; end_ms_ = blink_ms_ + period() * std::max(n, uint64_t(p_.blinks_min));
        }
        if (now >= end_ms_) begin();
    }

    void play(Sound s, uint64_t now, double ms) {
        sound_ = s; sound_end_ms_ = now + uint64_t(ms);
        if (++sound_seq_ == 0) sound_seq_ = 1;                        // 0 means: nothing yet
    }

    void sounds(uint64_t now, bool waits, bool moves, bool back) {
        if (sound_ != Sound::None && now >= sound_end_ms_) sound_ = Sound::None;

        if (horn_pressed_ && (!horned_ || double(now - horn_ms_) >= p_.horn_gap_ms)) {
            horned_ = true; horn_ms_ = now;
            play(Sound::Horn, now, p_.horn_ms);
        }
        horn_pressed_ = false;                                        // too soon after the last: dropped, not put off

        const bool known = std::isfinite(motion_.x) && std::isfinite(motion_.y);
        if (moves && placed_ && known && std::hypot(motion_.x - place_x_, motion_.y - place_y_) >= p_.place_m) {
            chimes_ = 0; placed_ = false;
        }
        if (!waits) waiting_ = false;
        else if (!waiting_) { waiting_ = true; waits_ms_ = now; }
        if (waits && double(now - waits_ms_) >= p_.chime_after_ms && chimes_ < p_.chime_max &&
            (!chimed_ || double(now - chime_ms_) >= p_.chime_again_ms) && sound_ != Sound::Horn) {
            chimed_ = true; chime_ms_ = now; ++chimes_;
            play(Sound::Chime, now, p_.chime_ms);
        }
        if (chimes_ > 0 && !placed_ && motion_.ts_ms && known) { placed_ = true; place_x_ = motion_.x; place_y_ = motion_.y; }

        if (!back) beeping_ = false;
        else if (!beeping_ || now >= beep_ms_) {
            const uint64_t every = uint64_t(p_.beep_every_ms);
            beep_ms_ = beeping_ && now - beep_ms_ < every ? beep_ms_ + every : now + every;
            beeping_ = true;
            if (sound_ == Sound::None) play(Sound::Back, now, p_.beep_ms);              // under another sound it is left out
        }
    }

    void explain(State& s, const char* blinks, const char* stops) const {
        const char* side = sides_ == 3 ? "both " : sides_ == 1 ? "left " : "right ";
        int n = 0;
        auto add = [&](const char* a, const char* b) {
            if (n < int(sizeof s.why)) n += std::snprintf(s.why + n, sizeof s.why - size_t(n), "%s%s%s", n ? ", " : "", a, b);
        };
        if (sides_) add(side, blinks);
        if (s.stop) add("stop ", stops);
        if (s.back) add("back", "");
        if (s.sound == Sound::Horn) add("horn", "");
        if (s.sound == Sound::Chime) add("chime", "");
    }

    Params p_;
    uint64_t now_ = 0;
    Request req_[2];                                                  // the person's, the chair's own
    Motion motion_;
    SpeedTrack track_;
    bool moving_ = false, backwards_ = false, slowed_ = false;
    uint64_t slowed_ms_ = 0;
    unsigned sides_ = 0;                                              // what blinks: 1 left, 2 right
    bool ending_ = false;
    uint64_t blink_ms_ = 0, last_blink_ms_ = 0, end_ms_ = 0;
    Sound sound_ = Sound::None;
    uint64_t sound_end_ms_ = 0;
    uint32_t sound_seq_ = 0;
    bool horn_known_ = false, horn_pressed_ = false, horned_ = false;
    uint32_t horn_seq_ = 0;
    uint64_t horn_ms_ = 0;
    bool waiting_ = false, chimed_ = false, placed_ = false, beeping_ = false;
    uint64_t waits_ms_ = 0, chime_ms_ = 0, beep_ms_ = 0;
    int chimes_ = 0;
    double place_x_ = 0, place_y_ = 0;
    uint32_t seq_ = 0;
    bool ticked_ = false;
    State last_;
};

}  // namespace signals
