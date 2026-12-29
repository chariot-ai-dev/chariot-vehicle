// params.hh: the connector's parameters, read strictly: a value that is not a number, does not fit or is out of
// range is an error, not a zero or something cut off. P is Theia's NodeParams, or anything with has() and str().
#pragma once
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>

#include "mavcore/terminator.hh"

namespace mavcore {

template <class P>
class ParamReader {
public:
    ParamReader(const P& p, std::string& error) : p_(p), error_(error) {}
    template <class T> void uint(const char* name, T& v) {
        std::string s; if (!text(name, s)) return;
        char* end = nullptr; errno = 0;
        const long long x = std::strtoll(s.c_str(), &end, 0);
        if (s.empty() || *end || errno || x < 0 || uint64_t(x) > std::numeric_limits<T>::max()) return bad(name, s);
        v = static_cast<T>(x);
    }
    void real(const char* name, float& v) {
        std::string s; if (!text(name, s)) return;
        char* end = nullptr; errno = 0;
        const double x = std::strtod(s.c_str(), &end);
        if (s.empty() || *end || errno || !std::isfinite(x)) return bad(name, s);
        v = static_cast<float>(x);
    }
    void flag(const char* name, bool& v) {
        std::string s; if (!text(name, s)) return;
        if (s == "true" || s == "1") v = true; else if (s == "false" || s == "0") v = false; else bad(name, s);
    }
private:
    bool text(const char* name, std::string& s) { if (!p_.has(name)) return false; s = p_.str(name); return true; }
    void bad(const char* name, const std::string& s) { if (error_.empty()) error_ = std::string(name) + " = '" + s.substr(0, 20) + "'"; }
    const P& p_; std::string& error_;
};

// The node's parameters over the defaults in `c`. What is wrong ends in c.error; the ranges are config_error()'s.
template <class P>
void read_params(const P& p, Config& c, float& state_hz) {
    ParamReader<P> r(p, c.error);
    r.uint("sysid", c.sysid); r.uint("compid", c.compid);
    r.real("v_max", c.v_max); r.real("omega_max", c.omega_max);
    r.real("accel_max", c.accel_max); r.real("decel_max", c.decel_max); r.real("alpha_max", c.alpha_max);
    r.real("wheelbase", c.wheelbase); r.real("steer_max", c.steer_max);
    r.uint("cmd_fresh_ms", c.cmd_fresh_ms); r.uint("first_cmd_ms", c.first_cmd_ms);
    r.uint("stale_ms", c.stale_ms); r.uint("down_ms", c.down_ms);
    r.uint("rc_steer_ch", c.rc_steer_ch); r.uint("rc_thr_ch", c.rc_thr_ch); r.uint("rc_deadband", c.rc_deadband);
    r.flag("arm_needs_position", c.arm_needs_position); r.flag("accept_ackermann", c.accept_ackermann);
    r.real("hz_attitude", c.hz_attitude); r.real("hz_local_pos", c.hz_local_pos);
    r.real("state_hz", state_hz);
    if (c.error.empty() && !(state_hz >= 0.1f && state_hz <= 50)) { c.error = "state_hz: not in 0.1..50"; }
    if (!(state_hz >= 0.1f && state_hz <= 50)) state_hz = 10;
}

}  // namespace mavcore
