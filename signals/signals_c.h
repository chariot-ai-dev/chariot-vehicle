/* The rules of signals.hh for the simulators: one chair, one object, called with the time. Same code as the service. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { SIG_NONE = 0, SIG_LEFT = 1, SIG_RIGHT = 2 };                               /* turn */
enum { SIG_SOUND_NONE = 0, SIG_SOUND_CHIME = 1, SIG_SOUND_HORN = 2, SIG_SOUND_BACK = 3 };
enum { SIG_PERSON = 1, SIG_DRIVE = 2 };                                           /* source */
typedef struct {            /* as system.signals SignalRequest */
    uint64_t ts_ms;
    int32_t source, turn, waits, fault, dark, reverses, light;                    /* light: 0 auto, 1 off, 2 on */
    uint32_t horn_seq, valid_ms;
} sig_request;
typedef struct {            /* what the chair does, from its controller */
    uint64_t ts_ms;         /* 0: never heard of */
    double v;               /* m/s, + forward */
    double x, y;            /* m, for "the same place" */
    int32_t armed, link_ok;
} sig_motion;
typedef struct {            /* as system.signals SignalState */
    uint64_t ts_ms;
    uint32_t seq;
    int32_t left, right, stop, tail, back, sound;
    uint32_t sound_seq, period_ms, on_ms, phase_ms;
    char why[48];
} sig_state;
void *sig_new(void);                                                              /* with the default parameters */
void sig_free(void *);
int sig_set(void *, const char *name, double value);                              /* a parameter by its name; 0: no such one, or out of range */
void sig_request_in(void *, const sig_request *, uint64_t now_ms);
void sig_motion_in(void *, const sig_motion *);
int sig_tick(void *, uint64_t now_ms, sig_state *out);                            /* 1: something changed since the last tick */
#ifdef __cplusplus
}
#endif
