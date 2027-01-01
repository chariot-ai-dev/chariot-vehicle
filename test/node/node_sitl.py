#!/usr/bin/env python3
"""node_sitl.py: the NODE-LEVEL test of the vehicle nodes.

MavCtrl + MavLink run under the Theia supervisor (the MavlinkTesterRig of the
chariot master) and talk to ArduRover SITL; this
probe drives them over TIPC only, the way a consuming workspace would:
  * MavCtlIf.Request            a clientServer call to MavCtrl's mux (0xD07D2601)
  * MavDriveCmd                 published on its pg group (TIPC name-sequence multicast, as a sender port does)
  * MavHealth / MavState / MavEvent / EgoState   received as a member of their pg groups

Run by test/node/run_node_sitl.sh (which starts SITL on the host and the rig in the container). Alone,
against a stack that is already up:   python3 test/node/node_sitl.py [--instance N]
Environment: VEHICLE_ART (system/vehicle/package.art in a tree where the imported packages resolve too; default:
this repository's, with links system/contracts and system/mavlink), CONTRACTS (a chariot-contracts checkout;
default: beside this repository).
  --fresh           SITL was booted by this run: the "no EgoState before the EKF has a position" step is
                    then mandatory (without it the step is SKIPPED when the EKF already has a position)
  --sitl-ctl DIR    the SITL control directory of run_node_sitl.sh (touch DIR/kill, DIR/start; the host
                    answers with DIR/kill.done, DIR/start.done). Without it the robustness step is SKIPPED.
Exit code: 0 when no step FAILed (and, with --fresh / --sitl-ctl, none was skipped).
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import sys
import threading
import time
from collections import deque
from pathlib import Path

PKG = Path(__file__).resolve().parents[2]            # the repository
CONTRACTS = Path(os.environ.get("CONTRACTS") or PKG.parent / "chariot-contracts")
ART = os.environ.get("VEHICLE_ART") or str(PKG / "system/vehicle/package.art")

LINK = {0: "DOWN", 1: "SYNC", 2: "UP", 3: "STALE"}
DRIVE = {0: "IDLE", 1: "ENGAGING", 2: "ACTIVE", 3: "ZEROING", 4: "YIELDED", 5: "ESTOP"}
REQ = {"STATUS": 0, "SET_MODE": 1, "ARM": 2, "DISARM": 3, "ENGAGE": 4, "DISENGAGE": 5, "ESTOP": 6, "RELEASE": 7}
MODES = {0: "MANUAL", 1: "ACRO", 3: "STEERING", 4: "HOLD", 5: "LOITER", 10: "AUTO", 11: "RTL",
         12: "SMART_RTL", 15: "GUIDED", 16: "INITIALISING"}
HOLD, GUIDED = 4, 15
HOME_LAT, HOME_LON = 47.397742, 8.545594             # test/sitl: --home 47.397742,8.545594,488,90

FEEDS = {                                            # name -> (art package, wire type = the pg group name)
    "health": ("system.mavlink", "system_mavlink_MavHealth"),
    "state":  ("system.mavlink", "system_mavlink_MavState"),
    "event":  ("system.mavlink", "system_mavlink_MavEvent"),
    "ego":    ("system.contracts", "system_contracts_EgoState"),
}
CMD_WIRE = "system_mavlink_MavDriveCmd"
REQ_WIRE = "system_mavlink_MavRequestCast"              # req_in: the requests as a feed, answered by a REPLY event
REFUSE = {0: "OK", 1: "LINK", 2: "MODE", 3: "NOT_ARMED", 4: "EKF", 5: "FAILSAFE", 6: "CMD_NOT_ZERO",
          7: "STICKS", 8: "ESTOP", 9: "BUSY", 10: "UNKNOWN_REQUEST", 11: "STALE_DATA", 12: "CONFIG",
          13: "STOPPING", 14: "TOO_SOON"}
EV_REPLY = 21


class Rig:
    """The probe: one client identity, four group memberships, one group publisher."""

    def __init__(self, instance: int):
        from artheia.gen_server.probe import ArtheiaContext, wire
        from artheia.gen_server.probe.pg import PgProbe
        import dataclasses
        self.wire = wire
        # every message is a contract: system.mavlink and system.contracts, both in chariot-contracts
        self.ctx = ArtheiaContext(ART, proto_root=str(CONTRACTS / "proto"))
        ref = self.ctx.ref("MavCtrl")
        # `theia start --instance N` shifts every node's TIPC instance by N
        self.target = dataclasses.replace(ref, tipc_instance=ref.tipc_instance + instance) if instance else ref
        # our own source address: NOT a node's (a probe bound at MavCtrl's address would take its calls)
        self.probe = self.ctx.probe_external(0x7E57D07D, (os.getpid() & 0xFFFF) | 0x10000,
                                             name="node_sitl").start()
        self.pg = PgProbe(self.probe, node_name="node_sitl-%d" % os.getpid(), sup_instance_=instance)
        self.pg.start_keepalive()                    # a group member is watched by the supervisor
        self.cls = {n: self.ctx.codec._message_class(pkg, flat) for n, (pkg, flat) in FEEDS.items()}
        self.cmd_cls = self.ctx.codec._message_class("system.mavlink", CMD_WIRE)
        self.lock = threading.Lock()
        self.q = {n: deque(maxlen=20000) for n in FEEDS}     # (rx monotonic s, message)
        self.count = {n: 0 for n in FEEDS}
        self.events = []                                     # (rx s, MavEvent), everything since the start
        for n, (_pkg, flat) in FEEDS.items():
            rep = self.pg.join(flat, self._on(n, wire.service_id(flat)))
            if int(rep.get("status", 1)) != 0:
                raise RuntimeError("pg join %s refused: %s" % (flat, rep))
        rep = self.pg._sup_join_call(CMD_WIRE, join=False)   # resolve only: the group's TIPC type
        if int(rep.get("status", 1)) != 0 or not int(rep.get("group_type", 0)):
            raise RuntimeError("cannot resolve the pg group %s: %s" % (CMD_WIRE, rep))
        self.cmd_group = int(rep["group_type"])
        rep = self.pg._sup_join_call(REQ_WIRE, join=False)
        if int(rep.get("status", 1)) != 0 or not int(rep.get("group_type", 0)):
            raise RuntimeError("cannot resolve the pg group %s: %s" % (REQ_WIRE, rep))
        self.req_group = int(rep["group_type"])
        self.req_cls = self.ctx.codec._message_class("system.mavlink", REQ_WIRE)
        self.cmd_sock = socket.socket(socket.AF_TIPC, socket.SOCK_RDM)
        self.cmd_seq = 0
        self.cmd_sent = 0
        self._pub = None
        self._pub_stop = threading.Event()
        self.last_cmd_s = 0.0

    def _on(self, name, sid):
        cls = self.cls[name]

        def h(fields):
            raw = fields.get("_raw")
            if raw is None or fields.get("_service_id") != sid:
                return
            m = cls()
            m.ParseFromString(raw)
            t = time.monotonic()
            with self.lock:
                self.q[name].append((t, m))
                self.count[name] += 1
                if name == "event":
                    self.events.append((t, m))
        return h

    def close(self):
        self.stop_cmd()
        try:
            self.pg.shutdown()
        finally:
            self.probe.stop()

    # ---- requests ----
    via_feed = False                                 # the fallback when the call path does not answer
    _nreq = 0

    def request(self, kind: str, mode: int = 0, timeout: float = 3.0) -> dict:
        if self.via_feed:
            # req_in + the REPLY event; link / drive / mode / armed come from the feeds a moment later
            Rig._nreq += 1
            src = "ns%d-%d" % (os.getpid() % 10000, Rig._nreq)
            mark = self.ev_mark()
            self.request_feed(kind, mode, src)
            ev = self.wait(lambda: [x for x in self.ev_since(mark) if x[1].kind == EV_REPLY and
                                    x[1].text == src][:1], timeout, 0.002)
            if not ev:
                raise TimeoutError("no REPLY event for %s on req_in in %.1f s" % (kind, timeout))
            time.sleep(0.15)
            h, st = self.last("health"), self.last("state")
            return {"refuse": ev[0][1].value, "reason": ev[0][1].name, "link": h.link if h else None,
                    "drive": h.drive if h else None, "mode": st.mode if st else None,
                    "armed": st.armed if st else None, "ekf_position_ok": st.ekf_position_ok if st else None}
        return self.probe.call(self.target, "Request", timeout=timeout, kind=REQ[kind], mode=mode,
                               source="node_sitl")

    def request_feed(self, kind: str, mode: int = 0, source: str = "node_sitl"):
        """The same request published on MavRequestFeed (req_in); the answer is a MavEvent REPLY."""
        pb = self.req_cls(kind=REQ[kind], mode=mode, source=source).SerializeToString()
        W = self.wire
        hdr = W.Header(msg_type=W.MSG_GEN_CAST, proto_len=len(pb), service_id=W.service_id(REQ_WIRE),
                       timestamp_ns=time.time_ns())
        self.cmd_sock.sendto(hdr.pack() + pb, (socket.TIPC_ADDR_NAMESEQ, self.req_group, 0, 0xFFFFFFFF))

    # ---- feeds ----
    def last(self, name):
        with self.lock:
            return self.q[name][-1][1] if self.q[name] else None

    def since(self, name, t0):
        with self.lock:
            return [(t, m) for t, m in self.q[name] if t >= t0]

    def n(self, name):
        with self.lock:
            return self.count[name]

    def wait(self, pred, timeout, period=0.02):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            v = pred()
            if v:
                return v
            time.sleep(period)
        return pred()

    def wait_last(self, name, cond, timeout):
        def p():
            m = self.last(name)
            return m if (m is not None and cond(m)) else None
        return self.wait(p, timeout)

    def ev_mark(self):
        with self.lock:
            return len(self.events)

    def ev_since(self, mark):
        with self.lock:
            return list(self.events[mark:])

    def wait_event(self, mark, name, timeout, cond=None):
        def p():
            for t, e in self.ev_since(mark):
                if e.name == name and (cond is None or cond(e)):
                    return (t, e)
            return None
        return self.wait(p, timeout)

    # ---- the command ----
    def send_cmd(self, v, omega):
        self.cmd_seq += 1
        pb = self.cmd_cls(ts_ms=int(time.monotonic() * 1000), v=v, omega=omega,
                          seq=self.cmd_seq).SerializeToString()
        W = self.wire
        hdr = W.Header(msg_type=W.MSG_GEN_CAST, proto_len=len(pb), service_id=W.service_id(CMD_WIRE),
                       timestamp_ns=time.time_ns())
        self.cmd_sock.sendto(hdr.pack() + pb, (socket.TIPC_ADDR_NAMESEQ, self.cmd_group, 0, 0xFFFFFFFF))
        self.cmd_sent += 1
        self.last_cmd_s = time.monotonic()

    def start_cmd(self, v, omega, hz=20.0):
        """Publish (v, omega) at hz until stop_cmd / the next start_cmd (which only changes the values)."""
        self._vw = (v, omega)
        if self._pub is not None:
            return
        self._pub_stop.clear()

        def loop():
            nxt = time.monotonic()
            while not self._pub_stop.is_set():
                self.send_cmd(*self._vw)
                nxt += 1.0 / hz
                self._pub_stop.wait(max(0.0, nxt - time.monotonic()))
        self._pub = threading.Thread(target=loop, daemon=True)
        self._pub.start()

    def stop_cmd(self):
        if self._pub is None:
            return
        self._pub_stop.set()
        self._pub.join(timeout=1.0)
        self._pub = None


class Report:
    def __init__(self):
        self.rows = []

    def add(self, name, ok, detail):
        tag = "PASS" if ok is True else ("SKIP" if ok is None else "FAIL")
        self.rows.append((tag, name, detail))
        print("%s  %-34s %s" % (tag, name, detail), flush=True)
        return ok is True

    def table(self):
        print("\n==== node-level SITL test: %d steps" % len(self.rows))
        for i, (tag, name, detail) in enumerate(self.rows, 1):
            print("%2d %s  %-34s %s" % (i, tag, name, detail))
        c = {t: sum(1 for r in self.rows if r[0] == t) for t in ("PASS", "FAIL", "SKIP")}
        print("==== %d PASS, %d FAIL, %d SKIP" % (c["PASS"], c["FAIL"], c["SKIP"]), flush=True)
        return c


def rate(samples):
    """Hz over the received samples [(t, m)] (first to last)."""
    return (len(samples) - 1) / (samples[-1][0] - samples[0][0]) if len(samples) > 2 else 0.0


def mean(xs):
    xs = list(xs)
    return sum(xs) / len(xs) if xs else float("nan")


def unwrap(hs):
    out, off, prev = [], 0.0, None
    for h in hs:
        if prev is not None:
            d = h - prev
            if d > math.pi:
                off -= 2 * math.pi
            elif d < -math.pi:
                off += 2 * math.pi
        prev = h
        out.append(h + off)
    return out


def app_pid():
    """The tester process (the supervisor's child `app`): the one started with --tipc=mavctrl=..."""
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                cmd = open("/proc/%s/cmdline" % d, "rb").read()
            except OSError:
                continue
            if b"--tipc=mavctrl=" in cmd:
                return int(d)
    return None


def fmt_reply(r):
    return "refuse=%s link=%s drive=%s mode=%s armed=%s ekf_pos=%s" % (
        r.get("reason"), LINK.get(r.get("link")), DRIVE.get(r.get("drive")),
        MODES.get(r.get("mode"), r.get("mode")), r.get("armed"), r.get("ekf_position_ok"))


def sitl_ctl(ctl: Path, what: str, timeout=30.0) -> bool:
    done = ctl / (what + ".done")
    if done.exists():
        done.unlink()
    (ctl / what).touch()
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if done.exists():
            return True
        time.sleep(0.05)
    return False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--instance", type=int, default=int(os.environ.get("THEIA_SUPERVISOR_INSTANCE", "0") or 0))
    ap.add_argument("--fresh", action="store_true")
    ap.add_argument("--sitl-ctl", default="")
    ap.add_argument("--ekf-timeout", type=float, default=120.0)
    ap.add_argument("--arm-timeout", type=float, default=120.0)
    a = ap.parse_args()
    rep = Report()
    T0 = time.monotonic()

    # the supervisor answers pg joins a moment after `theia start`: wait for it and for MavCtrl
    rig, err = None, None
    for _ in range(40):
        try:
            rig = Rig(a.instance)
            break
        except Exception as e:                       # noqa: BLE001
            err = e
            time.sleep(0.5)
    if rig is None:
        rep.add("probe attach", False, "no supervisor / pg groups: %r" % (err,))
        rep.table()
        return 1
    t_sub = time.monotonic()                         # from here every broadcast is received

    try:
        return run(rig, rep, a, t_sub, T0)
    finally:
        rig.close()


def run(rig: Rig, rep: Report, a, t_sub: float, T0: float) -> int:
    # ---- 1. Request(STATUS) ------------------------------------------------------------------------
    r, t = None, time.monotonic()
    for _ in range(4):
        try:
            r = rig.request("STATUS", timeout=2.0)
            break
        except Exception as e:                       # noqa: BLE001
            err = e
            time.sleep(0.5)
    if r is None:
        rig.wait(lambda: rig.last("health"), 5.0)
        mark = rig.ev_mark()
        try:
            rig.probe.reset_clients()
            rig.probe.call(rig.target, "Request", timeout=1.0, kind=0, source="callpath")
        except Exception:                            # noqa: BLE001
            pass
        stray = rig.wait(lambda: [x for x in rig.ev_since(mark) if x[1].kind == EV_REPLY and
                                  x[1].text == "callpath"][:1], 1.0)
        rep.add("Request(STATUS) answers", False, "no reply: %r; the CALL was %s; the remaining steps send their "
                "requests on req_in (MavRequestFeed)" % (err, "handled as a CAST (a REPLY event with our source "
                                                          "came back on event_out)" if stray else "not seen"))
        Rig.via_feed = True
        try:
            rig.request("STATUS")
        except Exception as e:                       # noqa: BLE001
            rep.add("req_in fallback", False, "%r" % (e,))
            rep.table()
            return 1
    else:
        t1 = time.monotonic()
        rig.request("STATUS")
        rep.add("Request(STATUS) answers", r.get("reason") == "OK" and r.get("refuse") == 0,
                "%s; round trip %.1f ms" % (fmt_reply(r), (time.monotonic() - t1) * 1e3))
        r = rig.probe.call(rig.target, "Request", kind=99, source="node_sitl")
        rep.add("unknown request refused", r.get("refuse") == 10 and r.get("reason") == "UNKNOWN_REQUEST",
                "kind=99 -> refuse=%s %s" % (r.get("refuse"), r.get("reason")))

    mark = rig.ev_mark()
    t = time.monotonic()
    rig.request_feed("STATUS", source="feed-%d" % os.getpid())
    ev = rig.wait(lambda: [x for x in rig.ev_since(mark) if x[1].kind == EV_REPLY and
                           x[1].text == "feed-%d" % os.getpid()][:1], 2.0)
    e = ev[0][1] if ev else None
    rep.add("req_in STATUS -> REPLY event", bool(e) and e.code == 0 and e.value == 0 and e.name == "OK",
            ("MavEvent kind=%d code=%d value=%d (%s) name=%s text=%s after %.1f ms" % (
                e.kind, e.code, e.value, REFUSE.get(e.value), e.name, e.text, (ev[0][0] - t) * 1e3))
            if e else "no REPLY event in 2 s")

    # ---- 2. the link -------------------------------------------------------------------------------
    h = rig.wait_last("health", lambda m: m.link == 2, 40.0)
    r = rig.request("STATUS")
    hl = rig.last("health")
    rep.add("link UP", bool(h) and r.get("link") == 2 and hl.transport_open,
            "MavHealth link=%s transport_open=%s hb_age=%d ms rx_frames=%d crc_err=%d seq_gaps=%d reopens=%d; "
            "reply link=%s; %.1f s after the probe's start" % (
                LINK.get(hl.link) if hl else None, hl.transport_open if hl else None, hl.hb_age_ms if hl else -1,
                hl.rx_frames if hl else -1, hl.rx_crc_errors if hl else -1, hl.rx_seq_gaps if hl else -1,
                hl.reopens if hl else -1, LINK.get(r.get("link")), time.monotonic() - T0))
    t_h = time.monotonic()
    time.sleep(3.0)
    hs = rig.since("health", t_h)
    rep.add("MavHealth rate ~2 Hz", 1.5 <= rate(hs) <= 2.6, "%.2f Hz (%d in 3 s)" % (rate(hs), len(hs)))

    # ---- 3. no EgoState before the EKF has a position ----------------------------------------------
    first_state = rig.wait(lambda: rig.since("state", t_sub)[:1], 5.0)
    ekf0 = bool(first_state and first_state[0][1].ekf_position_ok)
    if ekf0:
        detail = "the EKF already had a position when the probe started (EgoState count %d)" % rig.n("ego")
        rep.add("EgoState silent before EKF position", False if a.fresh else None, detail)
        t_ok = first_state[0][0]
    else:
        ok_state = rig.wait(lambda: [x for x in rig.since("state", t_sub) if x[1].ekf_position_ok][:1],
                            a.ekf_timeout, 0.05)
        if not ok_state:
            s = rig.last("state")
            rep.add("EgoState silent before EKF position", False,
                    "ekf_position_ok never became true in %.0f s (ekf_flags=0x%x gps_fix=%d)" % (
                        a.ekf_timeout, s.ekf_flags if s else 0, s.gps_fix if s else 0))
            rep.table()
            return 1
        t_ok = ok_state[0][0]
        # MavState is 10 Hz, EgoState goes out on the 10 ms tick: an EgoState may precede the first
        # MavState that shows the flag by one MavState period
        early = [t for t, _ in rig.since("ego", t_sub) if t < t_ok - 0.15]
        n_state_before = len([1 for t, _ in rig.since("state", t_sub) if t < t_ok])
        rep.add("EgoState silent before EKF position", len(early) == 0 and n_state_before > 0,
                "%.1f s without a position: %d MavState (ekf_position_ok=false), %d EgoState; "
                "position after %.1f s" % (t_ok - t_sub, n_state_before, len(early), t_ok - T0))

    # ---- 4. EgoState after -------------------------------------------------------------------------
    rig.wait(lambda: rig.since("ego", t_ok - 0.2)[:1], 3.0)
    t_e = time.monotonic()
    time.sleep(4.0)
    es = rig.since("ego", t_e)
    e_hz = rate(es)
    e = es[-1][1] if es else None
    ticks_ok = bool(es) and all(es[i + 1][1].tick == es[i][1].tick + 1 for i in range(len(es) - 1))
    rep.add("EgoState ~25 Hz with a position", 20.0 <= e_hz <= 27.0 and ticks_ok and
            abs(e.x) < 5 and abs(e.y) < 5 and abs(e.speed) < 0.2,
            "%.1f Hz (%d in 4 s, tick contiguous=%s); x=%.2f y=%.2f z=%.2f heading=%.3f rad speed=%.2f m/s "
            "sim_ns=%.1f s" % (e_hz, len(es), ticks_ok, e.x if e else 0, e.y if e else 0, e.z if e else 0,
                               e.heading if e else 0, e.speed if e else 0, (e.sim_ns if e else 0) / 1e9))
    rep.add("EgoState heading = east at home", bool(e) and abs(e.heading) < 0.15,
            "heading %.3f rad (SITL home heading 90 deg = ENU +x = 0)" % (e.heading if e else float("nan")))

    # ---- 5. MavState -------------------------------------------------------------------------------
    t_s = time.monotonic()
    time.sleep(4.0)
    ss = rig.since("state", t_s)
    s = ss[-1][1] if ss else None
    s_hz = rate(ss)
    rep.add("MavState ~10 Hz", 8.5 <= s_hz <= 10.5, "%.2f Hz (%d in 4 s)" % (s_hz, len(ss)))
    ok = bool(s) and s.link == 2 and s.mode in MODES and s.mode_name == MODES.get(s.mode) and \
        s.ekf_position_ok and (s.ekf_flags & 0x1) and (s.ekf_flags & 0x10) and \
        10.0 <= s.battery_v <= 17.0 and -1 <= s.battery_pct <= 100 and s.gps_fix >= 3 and s.gps_sats >= 6 and \
        abs(s.lat - HOME_LAT) < 1e-3 and abs(s.lon - HOME_LON) < 1e-3 and abs(s.roll) < 0.1 and \
        abs(s.pitch) < 0.1 and abs(s.yaw - math.pi / 2) < 0.15 and s.boot_ms > 0 and len(s.rc) == 8 and \
        len(s.servo) == 4 and (s.samples & 0x3F) == 0x3F and \
        max(s.heartbeat_age_ms, s.attitude_age_ms, s.position_age_ms, s.gps_age_ms, s.ekf_age_ms, s.sys_age_ms) < 2500
    rep.add("MavState fields plausible", ok,
            "mode=%d %s armed=%s sys_status=%d ekf_flags=0x%x pos_ok=%s vel_var=%.3f pos_var=%.3f | "
            "battery %.2f V %.2f A %d%% | gps fix=%d sats=%d hdop=%.2f lat=%.6f lon=%.6f alt=%.1f | "
            "rpy=%.3f/%.3f/%.3f boot_ms=%d | rc_channels=%d rc1=%d rc3=%d servo1=%d servo3=%d neutral=%s | "
            "samples=0x%x ages ms: heartbeat=%d attitude=%d position=%d gps=%d ekf=%d sys=%d (each < 2500)" % (
                s.mode, s.mode_name, s.armed, s.system_status, s.ekf_flags, s.ekf_position_ok, s.ekf_vel_var,
                s.ekf_pos_var, s.battery_v, s.battery_a, s.battery_pct, s.gps_fix, s.gps_sats, s.gps_hdop,
                s.lat, s.lon, s.alt, s.roll, s.pitch, s.yaw, s.boot_ms, s.rc_channels, s.rc[0], s.rc[2],
                s.servo[0], s.servo[2], s.sticks_neutral, s.samples, s.heartbeat_age_ms,
                s.attitude_age_ms, s.position_age_ms, s.gps_age_ms, s.ekf_age_ms, s.sys_age_ms) if s else "no MavState")

    # ---- 6. SET_MODE HOLD --------------------------------------------------------------------------
    r = rig.request("SET_MODE", mode=7)
    rep.add("SET_MODE 7 refused", r.get("reason") == "MODE", "mode 7 -> %s" % r.get("reason"))
    m0 = rig.last("state").mode
    mark = rig.ev_mark()
    t = time.monotonic()
    r = rig.request("SET_MODE", mode=HOLD)
    s = rig.wait_last("state", lambda m: m.mode == HOLD, 5.0)
    dt = time.monotonic() - t
    ev = rig.wait_event(mark, "MODE", 1.5, lambda e: e.code == HOLD) if m0 != HOLD else None
    ack = rig.wait_event(mark, "ACK", 1.5, lambda e: e.code == 176)
    rep.add("SET_MODE HOLD", r.get("reason") == "OK" and bool(s) and bool(ack) and ack[1].value == 0 and
            (m0 == HOLD or bool(ev)),
            "%s -> HOLD in %.2f s; reply %s; event MODE %s; ACK(176) result=%s" % (
                MODES.get(m0, m0), dt, r.get("reason"),
                ("code=%d %s" % (ev[1].code, ev[1].text)) if ev else ("-" if m0 == HOLD else "MISSING"),
                ack[1].value if ack else "MISSING"))

    # ---- 7. ARM ------------------------------------------------------------------------------------
    mark = rig.ev_mark()
    t = time.monotonic()
    tries, refusals, armed = 0, [], rig.last("state").armed
    while not armed and time.monotonic() - t < a.arm_timeout:
        tries += 1
        m2 = rig.ev_mark()
        r = rig.request("ARM")
        if r.get("reason") != "OK":
            refusals.append("node:%s" % r.get("reason"))
        else:
            ack = rig.wait_event(m2, "ACK", 2.5, lambda e: e.code == 400)
            if ack is None:
                refusals.append("no ACK")
            elif ack[1].value != 0:
                txt = [e.text for _, e in rig.ev_since(m2) if e.name == "STATUSTEXT"]
                refusals.append("ArduPilot result=%d %s" % (ack[1].value, " / ".join(txt)))
            if rig.wait_last("state", lambda m: m.armed, 1.5):
                armed = True
                break
        time.sleep(2.0)
    ev = rig.wait_event(mark, "ARMED", 1.5)
    uniq = []
    for x in refusals:
        if x not in uniq:
            uniq.append(x)
    rep.add("ARM", armed and bool(ev),
            "armed after %d request(s), %.1f s; event ARMED %s; refusals (%d): %s" % (
                tries, time.monotonic() - t, "seen" if ev else "MISSING", len(refusals),
                "; ".join(uniq) if uniq else "none"))
    if not armed:
        rep.table()
        return 1

    # ---- 8. ENGAGE ---------------------------------------------------------------------------------
    def engage(label):
        mark = rig.ev_mark()
        t = time.monotonic()
        r = rig.request("ENGAGE")
        rig.start_cmd(0.0, 0.0)                      # a command must follow within first_cmd_ms
        ev = rig.wait_event(mark, "ENGAGED", 4.0)
        hh = rig.wait_last("health", lambda m: m.drive == 2, 2.0)
        ss = rig.wait_last("state", lambda m: m.mode == GUIDED, 2.0)
        ok = r.get("reason") == "OK" and bool(ev) and bool(hh) and bool(ss)
        hl, sl = rig.last("health"), rig.last("state")
        rep.add(label, ok, "reply %s (drive=%s); event ENGAGED after %s; MavHealth drive=%s; MavState mode=%s" % (
            r.get("reason"), DRIVE.get(r.get("drive")), ("%.2f s" % (ev[0] - t)) if ev else "MISSING",
            DRIVE.get(hl.drive), sl.mode_name))
        return ok

    if not engage("ENGAGE -> ENGAGED, ACTIVE, GUIDED"):
        rig.stop_cmd()
        rig.request("DISENGAGE")
        rig.request("DISARM")
        rep.table()
        return 1

    # ---- 9. straight: v = 0.8, omega = 0, 20 Hz, 6 s -----------------------------------------------
    e0 = rig.last("ego")
    sp0 = rig.last("health").setpoints
    n0 = rig.cmd_sent
    t = time.monotonic()
    rig.start_cmd(0.8, 0.0)
    time.sleep(6.0)
    es = rig.since("ego", t)
    e1 = es[-1][1]
    v_end = mean(m.speed for tt, m in es if tt >= t + 4.0)
    v_max = max(m.speed for _, m in es)
    hl = rig.last("health")
    dx, dy = e1.x - e0.x, e1.y - e0.y
    rep.add("drive v=0.8: speed and +x", abs(v_end - 0.8) <= 0.12 and dx > 3.0 and abs(dy) < 0.6 and
            hl.drive == 2,
            "speed mean(last 2 s)=%.3f max=%.3f m/s; dx=%+.2f m dy=%+.2f m in 6 s; heading %.3f -> %.3f rad; "
            "%d commands sent (%.1f Hz), setpoints +%d, drive=%s" % (
                v_end, v_max, dx, dy, e0.heading, e1.heading, rig.cmd_sent - n0, (rig.cmd_sent - n0) / 6.0,
                hl.setpoints - sp0, DRIVE.get(hl.drive)))

    # ---- 10. left turn: omega = +0.4 ---------------------------------------------------------------
    t = time.monotonic()
    rig.start_cmd(0.8, 0.4)
    time.sleep(4.0)
    es = rig.since("ego", t)
    hd = unwrap([m.heading for _, m in es])
    dh = hd[-1] - hd[0]
    half = [(tt, h) for (tt, _), h in zip(es, hd) if tt >= t + 2.0]
    w_meas = (half[-1][1] - half[0][1]) / (half[-1][0] - half[0][0])
    yawspeed = rig.last("state").yawspeed
    w_ego = mean(m.yaw_rate for tt, m in es if tt >= t + 2.0)
    rep.add("left turn omega=+0.4: heading grows", dh > 0.8 and abs(w_meas - 0.4) <= 0.12 and
            abs(w_ego - 0.4) <= 0.12,
            "heading %+.3f rad in 4 s (%.3f -> %.3f); rate over the last 2 s %.3f rad/s, "
            "EgoState.yaw_rate %.3f; MavState.yawspeed %.3f rad/s (NED: negative = left)" % (
                dh, hd[0], hd[-1], w_meas, w_ego, yawspeed))

    # ---- 11. clamp ---------------------------------------------------------------------------------
    c0 = rig.last("health").clamped
    t = time.monotonic()
    rig.start_cmd(5.0, 0.0)
    time.sleep(3.0)
    es = rig.since("ego", t + 2.0)
    v_cl = max(m.speed for _, m in es)
    hl = rig.wait_last("health", lambda m: m.clamped > c0, 1.0) or rig.last("health")
    rep.add("command above v_max is clamped", hl.clamped > c0 and v_cl < 1.65,
            "v=5.0 asked: speed max %.3f m/s (v_max 1.5); MavHealth.clamped %d -> %d" % (v_cl, c0, hl.clamped))
    rig.start_cmd(0.8, 0.0)
    time.sleep(1.0)

    # ---- 12. the command stops: CMD_HOLD after 300 ms ----------------------------------------------
    mark = rig.ev_mark()
    rig.stop_cmd()
    t_last = rig.last_cmd_s
    hold = rig.wait_event(mark, "CMD_HOLD", 3.0)
    hh = rig.wait_last("health", lambda m: m.drive == 0, 2.0)
    ss = rig.wait_last("state", lambda m: m.mode == HOLD, 3.0)
    stopped = rig.wait_last("ego", lambda m: abs(m.speed) < 0.05, 6.0)
    t_stop = time.monotonic() - t_last
    stale = [e for _, e in rig.ev_since(mark) if e.name == "CMD_STALE"]
    hl, sl, el = rig.last("health"), rig.last("state"), rig.last("ego")
    ok = bool(hold) and not stale and 0.25 <= hold[0] - t_last <= 0.5 and bool(hh) and bool(ss) and \
        bool(stopped) and sl.armed
    rep.add("command stops: HOLD, IDLE", ok,
            "CMD_HOLD after %s (rule 1: 300 ms), %d CMD_STALE; drive=%s mode=%s armed=%s "
            "last_reason=%s; speed %.3f m/s %.1f s after the last command" % (
                ("%.0f ms" % ((hold[0] - t_last) * 1e3)) if hold else "MISSING", len(stale),
                DRIVE.get(hl.drive), sl.mode_name, sl.armed, hl.last_reason_name, el.speed, t_stop))

    # a command alone does not drive: no engage, no motion
    e0 = rig.last("ego")
    rig.start_cmd(0.8, 0.0)
    time.sleep(2.0)
    rig.stop_cmd()
    e1, hl = rig.last("ego"), rig.last("health")
    rep.add("commands without ENGAGE do nothing", math.hypot(e1.x - e0.x, e1.y - e0.y) < 0.15 and hl.drive == 0,
            "2 s of v=0.8 while IDLE: moved %.3f m, drive=%s" % (
                math.hypot(e1.x - e0.x, e1.y - e0.y), DRIVE.get(hl.drive)))
    time.sleep(0.5)                                  # let that command go stale (ARM / ENGAGE look at it)

    # ---- 13. ENGAGE again, drive, ESTOP ------------------------------------------------------------
    if not rig.last("state").armed:                  # ArduPilot may have disarmed meanwhile
        rig.request("ARM")
        rig.wait_last("state", lambda m: m.armed, 5.0)
    if engage("ENGAGE again"):
        rig.start_cmd(0.8, 0.0)
        time.sleep(3.0)
    v_before = rig.last("ego").speed
    mark = rig.ev_mark()
    t = time.monotonic()
    r = rig.request("ESTOP")
    ev = rig.wait_event(mark, "ESTOP", 1.0)
    dis = rig.wait_last("state", lambda m: not m.armed, 4.0)
    t_dis = time.monotonic() - t
    ss = rig.wait_last("state", lambda m: m.mode == HOLD, 3.0)
    hh = rig.wait_last("health", lambda m: m.drive == 5, 1.0)
    stopped = rig.wait_last("ego", lambda m: abs(m.speed) < 0.05, 6.0)
    t_stop = time.monotonic() - t
    evd = rig.wait_event(mark, "DISARMED", 1.0)
    hl, sl, el = rig.last("health"), rig.last("state"), rig.last("ego")
    rep.add("ESTOP: disarmed, HOLD, drive ESTOP", r.get("reason") == "OK" and r.get("drive") == 5 and bool(ev) and
            bool(dis) and bool(ss) and bool(hh) and bool(stopped) and bool(evd) and v_before > 0.5,
            "at %.2f m/s (commands still published): reply drive=%s; events ESTOP %s, DISARMED %s; disarmed "
            "after %.2f s; mode=%s drive=%s last_reason=%s; speed %.3f m/s after %.1f s" % (
                v_before, DRIVE.get(r.get("drive")), "seen" if ev else "MISSING", "seen" if evd else "MISSING",
                t_dis, sl.mode_name, DRIVE.get(hl.drive), hl.last_reason_name, el.speed, t_stop))
    rig.stop_cmd()
    time.sleep(0.5)
    r_arm = rig.request("ARM")
    r_eng = rig.request("ENGAGE")
    r_mode = rig.request("SET_MODE", mode=GUIDED)
    time.sleep(1.0)
    sl = rig.last("state")
    rep.add("ARM refused while ESTOP", r_arm.get("refuse") == 8 and r_arm.get("reason") == "ESTOP" and
            r_eng.get("reason") == "ESTOP" and r_mode.get("reason") == "ESTOP" and not sl.armed and sl.mode == HOLD,
            "ARM -> refuse=%s %s; ENGAGE -> %s; SET_MODE GUIDED -> %s; still armed=%s mode=%s" % (
                r_arm.get("refuse"), r_arm.get("reason"), r_eng.get("reason"), r_mode.get("reason"), sl.armed,
                sl.mode_name))
    mark = rig.ev_mark()
    t, rel = time.monotonic(), []
    while True:                                      # refused (ESTOP) until a heartbeat shows disarmed + HOLD
        r = rig.request("RELEASE")
        rel.append(r.get("reason"))
        if r.get("reason") == "OK" or time.monotonic() - t > 5.0:
            break
        time.sleep(0.25)
    ev = rig.wait_event(mark, "RELEASED", 1.0)
    hh = rig.wait_last("health", lambda m: m.drive == 0, 1.5)
    rep.add("RELEASE -> IDLE", r.get("reason") == "OK" and r.get("drive") == 0 and bool(ev) and bool(hh),
            "replies %s; drive=%s; event RELEASED %s; MavHealth drive=%s" % (
                ",".join(rel), DRIVE.get(r.get("drive")), "seen" if ev else "MISSING", DRIVE.get(rig.last("health").drive)))

    # ---- 14. the autopilot dies and comes back -----------------------------------------------------
    if not a.sitl_ctl:
        rep.add("SITL killed: DOWN", None, "no --sitl-ctl")
        rep.add("SITL restarted: UP again", None, "no --sitl-ctl")
    else:
        ctl = Path(a.sitl_ctl)
        pid0, h0 = app_pid(), rig.last("health")
        mark = rig.ev_mark()
        if not sitl_ctl(ctl, "kill"):
            rep.add("SITL killed: DOWN", False, "the host did not answer %s/kill" % ctl)
        else:
            t = time.monotonic()
            closed = rig.wait(lambda: [x for x in rig.since("health", t) if not x[1].transport_open][:1], 5.0)
            dn = rig.wait(lambda: [x for x in rig.since("health", t) if x[1].link == 0][:1], 10.0)
            ev_st = rig.wait_event(mark, "LINK_STALE", 0.5)
            ev_dn = rig.wait_event(mark, "LINK_DOWN", 0.5)
            time.sleep(1.5)
            n_ego = len(rig.since("ego", time.monotonic() - 1.0))
            n_state = len(rig.since("state", time.monotonic() - 1.0))
            pid1 = app_pid()
            try:
                r = rig.request("STATUS")
            except Exception as e:                   # noqa: BLE001
                r = {"reason": "no reply: %r" % (e,)}
            r_arm = rig.request("ARM") if r.get("reason") == "OK" else {}
            hl = rig.last("health")
            ok = bool(dn) and bool(closed) and dn[0][0] - t < 2.0 and not hl.transport_open and \
                hl.link == 0 and pid0 is not None and pid1 == pid0 and r.get("link") == 0 and \
                r_arm.get("reason") == "LINK" and n_ego == 0 and n_state >= 8 and bool(ev_st) and bool(ev_dn)
            rep.add("SITL killed: DOWN", ok,
                    "link DOWN after %s (the connection closed), transport_open=false after %s; events "
                    "LINK_STALE %s LINK_DOWN %s; now link=%s transport_open=%s hb_age=%d ms; app pid %s -> %s; "
                    "Request(STATUS) link=%s, ARM -> %s; last second: %d MavState, %d EgoState" % (
                        ("%.2f s" % (dn[0][0] - t)) if dn else "MISSING",
                        ("%.2f s" % (closed[0][0] - t)) if closed else "MISSING",
                        "seen" if ev_st else "MISSING", "seen" if ev_dn else "MISSING", LINK.get(hl.link),
                        hl.transport_open, hl.hb_age_ms, pid0, pid1, LINK.get(r.get("link")), r_arm.get("reason"),
                        n_state, n_ego))
            mark = rig.ev_mark()
            if not sitl_ctl(ctl, "start"):
                rep.add("SITL restarted: UP again", False, "the host did not answer %s/start" % ctl)
            else:
                t = time.monotonic()
                up = rig.wait(lambda: [x for x in rig.since("health", t) if x[1].link == 2][:1], 60.0)
                ego = rig.wait(lambda: rig.since("ego", up[0][0])[:1], a.ekf_timeout) if up else None
                hl, pid2 = rig.last("health"), app_pid()
                ev_up = rig.wait_event(mark, "LINK_UP", 0.5)
                r = rig.request("STATUS")
                rep.add("SITL restarted: UP again", bool(up) and hl.reopens > h0.reopens and pid2 == pid0 and
                        hl.transport_open and bool(ev_up) and r.get("link") == 2 and bool(ego),
                        "link UP %s after the restart, event LINK_UP %s; reopens %d -> %d; transport_open=%s; "
                        "app pid %s (unchanged=%s); EgoState again after %s; reply %s" % (
                            ("%.1f s" % (up[0][0] - t)) if up else "MISSING", "seen" if ev_up else "MISSING",
                            h0.reopens, hl.reopens, hl.transport_open, pid2, pid2 == pid0,
                            ("%.1f s" % (ego[0][0] - t)) if ego else "MISSING", fmt_reply(r)))

    hl = rig.last("health")
    print("counters at the end: rx_frames=%d crc_errors=%d seq_gaps=%d unknown=%d dropped_bytes=%d tx_frames=%d "
          "tx_dropped=%d setpoints=%d clamped=%d ack_timeouts=%d reopens=%d; received: %s; %.0f s" % (
              hl.rx_frames, hl.rx_crc_errors, hl.rx_seq_gaps, hl.rx_unknown, hl.rx_dropped_bytes, hl.tx_frames,
              hl.tx_dropped_frames, hl.setpoints, hl.clamped, hl.ack_timeouts, hl.reopens,
              ", ".join("%s %d" % (k, rig.n(k)) for k in FEEDS), time.monotonic() - T0))
    c = rep.table()
    strict_skip = c["SKIP"] and (a.fresh and a.sitl_ctl)
    return 0 if (c["FAIL"] == 0 and not strict_skip) else 1


if __name__ == "__main__":
    sys.exit(main())
