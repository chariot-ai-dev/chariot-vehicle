#!/usr/bin/env bash
# run_node_sitl.sh: the NODE-LEVEL test. MavCtrl + MavLink under the Theia supervisor against ArduRover SITL,
# driven over TIPC by test/node/node_sitl.py. The composition of the two nodes (MavlinkTester, MavlinkTesterRig)
# is the chariot master's (system/mavlink_tester): this repository has no composition. The stack and the probe run
# in the build container, SITL on the HOST (the host's build does not run in the container). Exit code = the test's.
#   test/node/run_node_sitl.sh [--build] [--keep]
# --build: codegen (artheia gen-fc of the master's tester) + bazel build first; without it `theia install` builds.
# --keep : keep the run directory (logs) also after a pass.
# Required (every path must be the same inside and outside the container):
#   WS          a chariot master checkout with system/mavlink_tester and manifest/mavlink_tester
#   CONTRACTS   a chariot-contracts checkout at the commit WS locks. This repository must be at the commit WS locks, or
#               be put in its place with an untracked $WS/.bazelrc.user (chariot scripts/lock.py dev-flags)
#   THEIA_ROOT  a Theia checkout with its environment (env.sh), at the commit WS locks
#   ARDUPILOT   an ArduPilot checkout with build/sitl/bin/ardurover
#   CTR         the container's script: `$CTR up`, `$CTR exec <command ...>`     CW_CTR  the container's name
#   SERVICES    a command in the container that starts etcd and iox-roudi, for when they do not run yet
#   RUN         the run directory
# Optional: INSTANCE (SITL instance, default 5: TCP 5760 + 10 * INSTANCE). Another simulated vehicle:
#   SITL_ARGS   replaces `--model rover-skid`    SITL_PARM  more parameter files (comma-separated), after wc.parm
#   PHYS_CMD    a host command to run beside SITL: the physics of `--model JSON`
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; PKG="$(cd "$HERE/../.." && pwd)"
: "${WS:?}" "${CONTRACTS:?}" "${THEIA_ROOT:?}" "${ARDUPILOT:?}" "${CTR:?}" "${CW_CTR:?}" "${SERVICES:?}" "${RUN:?}"
: "${INSTANCE:=5}" "${SITL_ARGS:=--model rover-skid}" "${PHYS_CMD:=}"
BUILD=0; KEEP=0
for a in "$@"; do case "$a" in --build) BUILD=1;; --keep) KEEP=1;; *) echo "unknown argument $a" >&2; exit 2;; esac; done
BIN="$ARDUPILOT/build/sitl/bin/ardurover"
[ -x "$BIN" ] || { echo "no $BIN" >&2; exit 2; }
[ -f "$WS/system/mavlink_tester/component.art" ] || { echo "no $WS/system/mavlink_tester/component.art" >&2; exit 2; }
PORT=$((5760 + 10 * INSTANCE))
"$CTR" up || exit 2
GW="$(docker inspect "$CW_CTR" -f '{{range .NetworkSettings.Networks}}{{.Gateway}}{{end}}')"
[ -n "$GW" ] || { echo "no docker gateway for $CW_CTR" >&2; exit 2; }
ss -ltn 2>/dev/null | grep -q ":$PORT " && { echo "TCP $PORT is in use (another SITL instance $INSTANCE?)" >&2; exit 2; }
mkdir -p "$RUN/ctl" "$RUN/sitl"
cin() { "$CTR" exec bash -lc "cd '$WS' && source '$THEIA_ROOT/env.sh' >/dev/null 2>&1 && export THEIA_WORKSPACE='$WS' && $1"; }

# the .art packages the composition imports (artheia resolves an import beside the importing package): links in WS,
# ignored there
link() { [ -e "$2" ] && [ ! -L "$2" ] && { echo "$2 exists and is not a link" >&2; exit 2; }; ln -sfn "$1" "$2"; }
link "$PKG/system/vehicle" "$WS/system/vehicle"
link "$CONTRACTS/system/contracts" "$WS/system/contracts"
link "$CONTRACTS/system/mavlink" "$WS/system/mavlink"
link "$CONTRACTS/system/signals" "$WS/system/signals"

D="$ARDUPILOT/Tools/autotest/default_params"
SITL_PID=""; PHYS_PID=""
start_sitl() {       # waits for a TCP connection on serial0 before it boots; the same directory = the same eeprom
    ( cd "$RUN/sitl" && exec "$BIN" -S $SITL_ARGS --speedup 1 -I"$INSTANCE" \
        --home 47.397742,8.545594,488,90 --defaults "$D/rover.parm,$D/rover-skid.parm,$PKG/test/sitl/wc.parm${SITL_PARM:+,$SITL_PARM}" \
        >> "$RUN/sitl.log" 2>&1 < /dev/null ) &
    SITL_PID=$!
}
start_phys() {
    [ -n "$PHYS_CMD" ] || return 0
    bash -c "exec $PHYS_CMD" >> "$RUN/phys.log" 2>&1 &
    PHYS_PID=$!
}
stop_sitl() { [ -n "$SITL_PID" ] && { kill "$SITL_PID" 2>/dev/null; wait "$SITL_PID" 2>/dev/null; }; SITL_PID=""; }

CFG="$WS/deploy/config/central/app.json"                        # the node's config override: the endpoint
CFG_OLD=""; [ -f "$CFG" ] && CFG_OLD="$(cat "$CFG")"
RC=1
cleanup() {
    touch "$RUN/ctl/stop"
    cin "theia stop >/dev/null 2>&1; cp install/central/supervisor.log '$RUN/supervisor.log' 2>/dev/null; cp /tmp/theia/app.log '$RUN/app.log' 2>/dev/null" || true
    stop_sitl
    [ -n "$PHYS_PID" ] && { kill "$PHYS_PID" 2>/dev/null; wait "$PHYS_PID" 2>/dev/null; }
    if [ -n "$CFG_OLD" ]; then printf '%s\n' "$CFG_OLD" > "$CFG"; else rm -f "$CFG"; fi
    if [ "$RC" = 0 ] && [ "$KEEP" = 0 ]; then rm -rf "$RUN"; else echo "logs: $RUN"; fi
}
trap cleanup EXIT

mkdir -p "$(dirname "$CFG")"
printf '{"nodes": {"mav_ctrl": {"endpoint": "tcp:%s:%s"}}}\n' "$GW" "$PORT" > "$CFG"

# the container: etcd + RouDi, no earlier stack, (codegen + build), manifest, install
cin "pgrep -x etcd >/dev/null && pgrep -x iox-roudi >/dev/null || ($SERVICES) >/dev/null 2>&1; theia stop >/dev/null 2>&1; true"
if [ "$BUILD" = 1 ]; then
    cin 'artheia gen-fc system/mavlink_tester/component.art --out apps --proto-out proto &&
         bazel build //apps/MavlinkTester/main:all' > "$RUN/build.log" 2>&1 || { tail -30 "$RUN/build.log"; exit 2; }
fi
cin 'artheia gen-manifest system/mavlink_tester/component.art manifest/mavlink_tester/manifest.py &&
     theia manifest mavlink_tester && theia install mavlink_tester --machine central' > "$RUN/install.log" 2>&1 || { tail -30 "$RUN/install.log"; exit 2; }
grep -q "tcp:$GW:$PORT" "$WS/install/central/config/app.json" || { echo "the endpoint is not in install/central/config/app.json" >&2; exit 2; }

start_phys
start_sitl
sleep 1
kill -0 "$SITL_PID" 2>/dev/null || { cat "$RUN/sitl.log"; exit 2; }
# the probe asks for the autopilot's death and return through $RUN/ctl (it runs in the container)
( while [ ! -e "$RUN/ctl/stop" ]; do
      if [ -e "$RUN/ctl/kill" ]; then rm -f "$RUN/ctl/kill"; stop_sitl; echo "--- killed" >> "$RUN/sitl.log"; touch "$RUN/ctl/kill.done"; fi
      if [ -e "$RUN/ctl/start" ]; then rm -f "$RUN/ctl/start"; start_sitl; touch "$RUN/ctl/start.done"; fi
      sleep 0.1
  done; stop_sitl ) &
CTL_PID=$!
SITL_PID=""                                                      # the control loop owns SITL from here

cin ': > install/central/supervisor.log; theia start central -d' > "$RUN/start.log" 2>&1 || { tail -5 "$RUN/start.log"; }
cin "VEHICLE_ART='$WS/system/vehicle/package.art' CONTRACTS='$CONTRACTS' python3 -u '$HERE/node_sitl.py' --fresh --sitl-ctl '$RUN/ctl'" 2>&1 | tee "$RUN/test.log"
RC=${PIPESTATUS[0]}
touch "$RUN/ctl/stop"; wait "$CTL_PID" 2>/dev/null
if [ "$RC" != 0 ]; then
    echo "--- supervisor.log (tail)"; cin 'tail -30 install/central/supervisor.log'
    echo "--- sitl.log (tail)"; tail -15 "$RUN/sitl.log"
fi
exit "$RC"
