// The C interface of the rules: only the types change here.
#include "signals/signals_c.h"

#include <new>

#include "signals/signals.hh"

namespace {
signals::Signals& of(void* p) { return *static_cast<signals::Signals*>(p); }
}  // namespace

extern "C" {

void* sig_new(void) {
    auto* s = new (std::nothrow) signals::Signals();
    if (s) s->horn_from(0);                     // a simulation begins at its beginning: the first press counts
    return s;
}

void sig_free(void* p) { delete static_cast<signals::Signals*>(p); }

int sig_set(void* p, const char* name, double value) { return p && of(p).params().set(name, value) ? 1 : 0; }

void sig_request_in(void* p, const sig_request* r, uint64_t now_ms) {
    if (!p || !r) return;
    signals::Request q;
    q.ts_ms = r->ts_ms;
    q.source = static_cast<signals::Source>(r->source);
    q.turn = static_cast<signals::Turn>(r->turn);
    q.waits = r->waits; q.fault = r->fault; q.dark = r->dark; q.reverses = r->reverses;
    q.light = static_cast<signals::Light>(r->light);
    q.horn_seq = r->horn_seq; q.valid_ms = r->valid_ms;
    of(p).request(q, now_ms);
}

void sig_motion_in(void* p, const sig_motion* m) {
    if (!p || !m) return;
    signals::Motion q;
    q.ts_ms = m->ts_ms; q.v = m->v; q.x = m->x; q.y = m->y; q.armed = m->armed;
    q.link = m->link_ok ? signals::Link::Ok : m->ts_ms ? signals::Link::Lost : signals::Link::Unknown;
    of(p).motion(q);
}

int sig_tick(void* p, uint64_t now_ms, sig_state* out) {
    if (!p || !out) return 0;
    signals::State s;
    const bool changed = of(p).tick(now_ms, s);
    *out = sig_state{};
    out->ts_ms = s.ts_ms; out->seq = s.seq;
    out->left = s.left; out->right = s.right; out->stop = s.stop;
    out->tail = s.tail; out->back = s.back;
    out->sound = static_cast<int32_t>(s.sound); out->sound_seq = s.sound_seq;
    out->period_ms = s.period_ms; out->on_ms = s.on_ms; out->phase_ms = s.phase_ms;
    static_assert(sizeof out->why == sizeof s.why, "why");
    std::memcpy(out->why, s.why, sizeof s.why);
    return changed ? 1 : 0;
}

}  // extern "C"
