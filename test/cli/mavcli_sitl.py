#!/usr/bin/env python3
"""mavcli_sitl.py --endpoint tcp:127.0.0.1:5790 --gcs tcp:127.0.0.1:5792 [...]: mavcli against ArduRover SITL
(run by test/sitl/run_sitl.sh with SITL_TEST=this). Every subcommand, its JSON result judged; the override is
watched on the second link (monitor) at the same time; the CLI's CPU while streaming at 20 Hz is reported.
Exit code = the number of failed checks."""
import json, os, subprocess, sys, time

CLI = os.environ.get("MAVCLI") or sys.exit("MAVCLI: the bench build of the command line (//cli:mavcli_bench); these checks stream RC overrides")


def run(*args, timeout=10.0, ep=None):
    cmd = [CLI] + list(args) + ["--endpoint", ep or EP, "--timeout", str(timeout)]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout + 60)
    lines = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
    return p.returncode, lines


def main():
    global EP
    a = sys.argv[1:]
    EP = a[a.index("--endpoint") + 1]; GCS = a[a.index("--gcs") + 1]
    fails = 0

    def check(name, cond, res):
        nonlocal fails
        fails += not cond
        print("%s %-34s %s" % ("PASS" if cond else "FAIL", name, json.dumps(res)[:330]))

    rc, r = run("wait-heartbeat", timeout=20)
    check("wait-heartbeat", rc == 0 and r[-1]["ok"] and r[-1]["target"] == 1, r[-1])
    # the GCS id RC overrides are taken from (ArduPilot renamed it: SYSID_MYGCS -> MAV_GCS_SYSID)
    rc, r = run("param-get", "MAV_GCS_SYSID", timeout=4)
    if rc != 0: rc, r = run("param-get", "SYSID_MYGCS", timeout=4)
    check("param-get the GCS sysid = 255", rc == 0 and r[-1]["value"] == 255, r[-1])
    rc, r = run("param-get", "NO_SUCH_PARAM", timeout=4)
    check("param-get unknown -> refused", rc == 1 and not r[-1]["ok"], r[-1])
    rc, r = run("param-set", "CRUISE_SPEED", "1.5")
    check("param-set CRUISE_SPEED 1.5", rc == 0 and abs(r[-1]["new"] - 1.5) < 1e-6, r[-1])
    old = r[-1].get("old", 2.0)
    rc, r = run("param-get", "CRUISE_SPEED")
    check("param-get confirms", rc == 0 and abs(r[-1]["value"] - 1.5) < 1e-6, r[-1])
    run("param-set", "CRUISE_SPEED", str(old))
    rc, r = run("mode", "HOLD")
    check("mode HOLD", rc == 0 and r[-1]["mode"] == "HOLD", r[-1])
    rc, r = run("mode", "BOGUS")
    check("mode BOGUS -> usage error", rc == 2, r[-1] if r else {})
    rc, r = run("mode", "MANUAL")
    check("mode MANUAL", rc == 0 and r[-1]["mode"] == "MANUAL", r[-1])
    # arm: right after boot the pre-arm checks refuse (EKF / GPS): the reason is reported; retry until it arms
    refusal, armed, t0 = None, None, time.time()
    while time.time() - t0 < 90:
        rc, r = run("arm", timeout=6)
        if rc == 0: armed = r[-1]; break
        refusal = refusal or r[-1]
        time.sleep(2)
    if refusal: check("arm refused early: a reason", refusal["reason"] not in (None, ""), refusal)
    check("arm", armed is not None and armed["armed"], armed or {})
    # a refusal on purpose: disarmed, the throttle held high (an override on link 2) -> arm refused, with the reason
    run("disarm")
    ov = subprocess.Popen([CLI, "rc-override", "3=1900", "--for", "5", "--rate", "10", "--endpoint", GCS, "--timeout", "10"], stdout=subprocess.PIPE, text=True)
    time.sleep(1.5)
    rc, r = run("arm", timeout=5)
    ov.communicate(timeout=30)
    check("arm refused (throttle high): reason", rc == 1 and not r[-1]["armed"] and r[-1]["reason"] not in (None, "", "no reason given"), r[-1])
    time.sleep(1.0)
    rc, r = run("arm", timeout=10)
    check("arm again", rc == 0 and r[-1]["armed"], r[-1])
    # rc-override: throttle (ch3) in MANUAL while armed, 20 Hz for 8 s; the second link watches the outputs
    mon = subprocess.Popen([CLI, "monitor", "--for", "7", "--msgs", "SERVO_OUTPUT_RAW,RC_CHANNELS", "--max-rate", "5", "--request", "10",
                            "--endpoint", GCS, "--timeout", "10"], stdout=subprocess.PIPE, text=True)
    time.sleep(1.0)
    rc, r = run("rc-override", "3=1800,1=1500", "--for", "8", "--rate", "20", timeout=20)
    res = r[-1]
    mout = [json.loads(l) for l in mon.communicate(timeout=40)[0].splitlines() if l.startswith("{")]
    servo = [m for m in mout if m.get("msg") == "SERVO_OUTPUT_RAW"]
    rcch = [m for m in mout if m.get("msg") == "RC_CHANNELS"]
    moved = any(abs(s["servo"][0] - 1500) > 50 or abs(s["servo"][2] - 1500) > 50 for s in servo)
    check("rc-override 20 Hz 8 s", rc == 0 and res["ok"] and 18.5 < res["rate_hz"] < 21.5, res)
    check("override seen in RC_CHANNELS (link 2)", any(m["ch"][2] == 1800 for m in rcch), {"rc_channels": len(rcch), "ch3": [m["ch"][2] for m in rcch][:8]})
    check("override moves the outputs (link 2)", moved, {"servo_msgs": len(servo), "servo1,3": [(s["servo"][0], s["servo"][2]) for s in servo][:6]})
    check("monitor rate-limited (<= 5/s per type)", mout[-1]["ok"] and len(servo) <= 5 * 7 + 2, mout[-1])
    check("CPU while streaming at 20 Hz", res.get("stream_cpu_pct", 99) < 2.0, {"stream_cpu_pct": res.get("stream_cpu_pct"), "cpu_pct": res["cpu_pct"]})
    # after the release, RC 3 is back to the (SITL) radio
    rc, r = run("monitor", "--for", "2", "--msgs", "RC_CHANNELS", "--max-rate", "2", "--request", "5", timeout=6)
    chs = [m["ch"][2] for m in r if m.get("msg") == "RC_CHANNELS"]
    check("released after the stream", chs and all(c != 1800 for c in chs[-2:]), {"ch3": chs})
    # one process: override + watch the outputs on the SAME link (as on the RPMsg tty)
    rc, r = run("rc-override", "3=1700", "--for", "4", "--rate", "20", "--msgs", "SERVO_OUTPUT_RAW", "--max-rate", "4", timeout=10)
    sv = [m for m in r if m.get("msg") == "SERVO_OUTPUT_RAW"]
    check("rc-override --msgs on one link", rc == 0 and len(sv) >= 3 and any(abs(m["servo"][2] - 1500) > 50 for m in sv),
          {"servo3": [m["servo"][2] for m in sv][:10], "counts": r[-1].get("counts")})
    rc, r = run("estop")
    check("estop -> disarmed + HOLD", rc == 0 and not r[-1]["armed"] and r[-1]["mode"] == "HOLD", r[-1])
    rc, r = run("disarm")
    check("disarm (already disarmed)", rc == 0 and not r[-1]["armed"], r[-1])
    rc, r = run("monitor", "--for", "3", "--msgs", "HEARTBEAT,ATTITUDE,SYS_STATUS,STATUSTEXT", "--max-rate", "2", "--request", "4", timeout=8)
    per = r[-1]["counts"]; lines = [m for m in r if "msg" in m]
    hb = sum(1 for m in lines if m["msg"] == "HEARTBEAT"); att = sum(1 for m in lines if m["msg"] == "ATTITUDE")
    check("monitor 3 s: lines rate-limited", r[-1]["ok"] and 0 < hb <= 7 and 0 < att <= 7, {"counts": per, "printed_hb": hb, "printed_att": att})
    rc, r = run("wait-heartbeat", timeout=3, ep="tcp:127.0.0.1:1")
    check("a dead endpoint -> exit 2", rc == 2, r[-1] if r else {})
    print("==== %d FAIL" % fails)
    return fails


if __name__ == "__main__":
    sys.exit(main())
