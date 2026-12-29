#!/usr/bin/env python3
"""session_sitl.py --endpoint tcp:.. [...]: 'mavcli session' against ArduRover SITL (run by run_sitl.sh with
SITL_TEST=this): one process drives the bench pattern: stream the throttle high, try to arm (refused,
with the reason), centre it, arm, drive (servo outputs move), stop the stream, estop; results matched by id.
Exit code = failed checks."""
import json, os, subprocess, sys, threading, time, queue

CLI = os.environ.get("MAVCLI") or sys.exit("MAVCLI: the bench build of the command line (//cli:mavcli_bench); these checks stream RC overrides")


def main():
    a = sys.argv[1:]; ep = a[a.index("--endpoint") + 1]
    p = subprocess.Popen([CLI, "session", "--endpoint", ep, "--timeout", "20", "--msgs", "HEARTBEAT,STATUSTEXT,SERVO_OUTPUT_RAW", "--max-rate", "4"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    lines = queue.Queue()
    threading.Thread(target=lambda: [lines.put(json.loads(l)) for l in p.stdout if l.startswith("{")], daemon=True).start()
    msgs, results = [], {}

    def drain(t):
        end = time.time() + t
        while time.time() < end:
            try: m = lines.get(timeout=0.1)
            except queue.Empty: continue
            if "msg" in m: msgs.append(m)
            elif "id" in m: results[m["id"]] = m
            elif "session" in m: results["session_" + str(m["session"])] = m

    def cmd(c, wait=12):
        p.stdin.write(json.dumps(c) + "\n"); p.stdin.flush()
        end = time.time() + wait
        while c["id"] not in results and time.time() < end: drain(0.2)
        return results.get(c["id"], {"ok": False, "error": "no result"})

    fails = 0
    def check(name, cond, r):
        nonlocal fails; fails += not cond
        print("%s %-40s %s" % ("PASS" if cond else "FAIL", name, json.dumps(r)[:260]))

    drain(25)                                   # the session line, after the autopilot's heartbeat
    check("session started", results.get("session_True", {}).get("target") == 1, results.get("session_True", {}))
    r = cmd({"id": 1, "cmd": "status"}); check("status", r["ok"], r)
    r = cmd({"id": 2, "cmd": "param-get", "name": "CRUISE_SPEED"}); check("param-get", r["ok"] and r["value"] > 0, r)
    old = r.get("value", 2.0)
    r = cmd({"id": 3, "cmd": "param-set", "name": "CRUISE_SPEED", "value": 1.25}); check("param-set", r["ok"] and abs(r["new"] - 1.25) < 1e-6, r)
    cmd({"id": 4, "cmd": "param-set", "name": "CRUISE_SPEED", "value": old})
    r = cmd({"id": 5, "cmd": "interval", "msg": "SERVO_OUTPUT_RAW", "hz": 4}); check("interval SERVO_OUTPUT_RAW 4 Hz", r["ok"], r)
    r = cmd({"id": 6, "cmd": "mode", "mode": "MANUAL"}); check("mode MANUAL", r["ok"] and r["mode"] == "MANUAL", r)
    r = cmd({"id": 7, "cmd": "rc", "ch": {"3": 1900}, "rate": 20}); check("rc stream throttle high", r["ok"] and r["streaming"], r)
    time.sleep(1.0)
    # wait until the pre-arm checks pass in general (early boot), then the throttle refusal
    t0 = time.time(); r = {}
    while time.time() - t0 < 60:
        r = cmd({"id": 100 + int(time.time() - t0), "cmd": "arm", "timeout": 5})
        if "Throttle" in (r.get("reason") or "") or r.get("ok"): break
        time.sleep(2)
    check("arm refused while streaming throttle high", not r["ok"] and "Throttle" in (r.get("reason") or ""), r)
    r = cmd({"id": 8, "cmd": "rc", "ch": {"3": 1500}, "rate": 20}); check("rc centre", r["ok"], r)
    time.sleep(0.5)
    r = cmd({"id": 9, "cmd": "arm", "timeout": 10}); check("arm", r["ok"] and r["armed"], r)
    n0 = len(msgs)
    r = cmd({"id": 10, "cmd": "rc", "ch": {"1": 1800, "3": 1800}, "rate": 20}); check("rc drive", r["ok"], r)
    drain(3.0)
    servo = [m for m in msgs[n0:] if m["msg"] == "SERVO_OUTPUT_RAW"]
    check("servo outputs move (same process)", any(abs(m["servo"][0] - 1500) > 50 for m in servo), {"servo1": [m["servo"][0] for m in servo][:10]})
    check("messages rate-limited (<= 4/s)", 0 < len(servo) <= 4 * 3 + 2, {"servo_msgs_in_3s": len(servo)})
    r = cmd({"id": 11, "cmd": "rc", "ch": None}); check("rc stop (radio silent)", r["ok"] and not r["streaming"] and r["sent"] > 50, r)
    r = cmd({"id": 12, "cmd": "estop"}); check("estop", r["ok"] and not r["armed"] and r["mode"] == "HOLD", r)
    r = cmd({"id": 13, "cmd": "bogus"}); check("unknown command refused", not r["ok"], r)
    p.stdin.write("this is not json\n"); p.stdin.flush()
    p.stdin.write(json.dumps({"id": 14, "cmd": "quit"}) + "\n"); p.stdin.flush()
    p.wait(timeout=10); drain(0.5)
    end = results.get("session_False", {})
    check("session ends with a summary", end.get("tx", 0) > 50, end)
    hb = [m for m in msgs if m["msg"] == "HEARTBEAT"]; tx = [m for m in msgs if m["msg"] == "STATUSTEXT"]
    check("heartbeats + texts streamed", len(hb) > 5 and len(tx) > 0, {"heartbeats": len(hb), "texts": [m["text"] for m in tx][:6]})
    print("==== %d FAIL" % fails)
    return fails


if __name__ == "__main__":
    sys.exit(main())
