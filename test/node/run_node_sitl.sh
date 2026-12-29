#!/usr/bin/env bash
# run_node_sitl.sh: the NODE-LEVEL test. MavCtrl + MavLink under the Theia supervisor (MavlinkTesterRig, in
# the build container) against ArduRover SITL (on the HOST: the host's build does not run in the container),
# driven over TIPC by test/node/node_sitl.py (in the container). Exit code = the test's.
#   test/node/run_node_sitl.sh [--build] [--keep]
# --build: codegen (gen-fc-lib, gen-fc) + bazel build first (theia install builds the binary anyway).
# --keep : keep the run directory (logs) also after a pass.
# Env: ARDUPILOT (checkout with build/sitl/bin/ardurover), CTR (the container's ctr.sh), INSTANCE (SITL
# instance, default 5: TCP 5760 + 10 * INSTANCE), RUN (run directory; must be visible in the container),
# MODEL (rover-skid: ArduPilot's own skid rover | chair: the JSON physics backend = the CHAIR'S PLANT, carla_ws
# chairsim_sitl on chariot_ws config/chair_plant.json = the same loop as the CARLA SIL's ChairSim, KINEMATIC-PLANT.md),
# CHAIRSIM_SITL (the chairsim_sitl binary: carla_ws bazel-bin/chairsim/chairsim_sitl, host build).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; PKG="$(cd "$HERE/../.." && pwd)"
: "${ARDUPILOT:=/path/to/chariot/ardupilot}"
: "${CW_HOST_DATA:=/path/to/chariot}"
: "${CTR:=$CW_HOST_DATA/ctr.sh}"
: "${CW_CTR:=chariot-ws}"
: "${INSTANCE:=5}"
: "${RUN:=$CW_HOST_DATA/scratch/node-test/run-$(date +%Y%m%d-%H%M%S)}"
BUILD=0; KEEP=0
for a in "$@"; do case "$a" in --build) BUILD=1;; --keep) KEEP=1;; *) echo "unknown argument $a" >&2; exit 2;; esac; done
: "${MODEL:=rover-skid}"
BIN="$ARDUPILOT/build/sitl/bin/ardurover"
[ -x "$BIN" ] || { echo "no $BIN" >&2; exit 2; }
PORT=$((5760 + 10 * INSTANCE))
WS="$(cd "$PKG/../.." && pwd)"                                   # chariot_ws
CPKG="$CW_HOST_DATA/stack/chariot_ws/${PKG#"$WS"/}"              # the package as the container sees it
"$CTR" up || exit 2
GW="$(docker inspect "$CW_CTR" -f '{{range .NetworkSettings.Networks}}{{.Gateway}}{{end}}')"
[ -n "$GW" ] || { echo "no docker gateway for $CW_CTR" >&2; exit 2; }
ss -ltn 2>/dev/null | grep -q ":$PORT " && { echo "TCP $PORT is in use (another SITL instance $INSTANCE?)" >&2; exit 2; }
mkdir -p "$RUN/ctl" "$RUN/sitl"
cin() { "$CTR" exec bash -lc "cd '$CPKG' && source local_setup.sh >/dev/null 2>&1 && export USE_BAZEL_VERSION=9.1.1 && $1"; }

D="$ARDUPILOT/Tools/autotest/default_params"
SITL_PID=""; PHYS_PID=""
SIM_ARGS=(--model rover-skid)
if [ "$MODEL" = chair ]; then   # the chair's plant as SITL's physics (UDP 9032 + 10 * INSTANCE)
    : "${CHAIRSIM_SITL:=$WS/packages/carla_ws/bazel-bin/chairsim/chairsim_sitl}"
    [ -x "$CHAIRSIM_SITL" ] || { echo "no $CHAIRSIM_SITL (bazel build //chairsim:chairsim_sitl in carla_ws)" >&2; exit 2; }
    SIM_PORT=$((9032 + 10 * INSTANCE))
    SIM_ARGS=(--model JSON --sim-address 127.0.0.1 --sim-port-out "$SIM_PORT")
    SITL_PARM="$WS/config/ardurover_chair.parm${SITL_PARM:+,$SITL_PARM}"   # THE chair parameter set (speed feed-forward)
fi
start_sitl() {       # waits for a TCP connection on serial0 before it boots; the same directory = the same eeprom
    ( cd "$RUN/sitl" && exec "$BIN" -S "${SIM_ARGS[@]}" --speedup 1 -I"$INSTANCE" \
        --home 47.397742,8.545594,488,90 --defaults "$D/rover.parm,$D/rover-skid.parm,$PKG/test/sitl/wc.parm${SITL_PARM:+,$SITL_PARM}" \
        >> "$RUN/sitl.log" 2>&1 < /dev/null ) &
    SITL_PID=$!
}
start_phys() {
    [ "$MODEL" = chair ] || return 0
    "$CHAIRSIM_SITL" "$WS/config/chair_plant.json" --port "$SIM_PORT" --log "$RUN/plant.csv" >> "$RUN/chairsim.log" 2>&1 &
    PHYS_PID=$!
}
stop_sitl() { [ -n "$SITL_PID" ] && { kill "$SITL_PID" 2>/dev/null; wait "$SITL_PID" 2>/dev/null; }; SITL_PID=""; }

CFG="$PKG/deploy/config/central/app.json"                        # the node's config override: the endpoint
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
cin 'pgrep -x etcd >/dev/null && pgrep -x iox-roudi >/dev/null || (cd $CW_DATA/setup && ./30-etcd.sh && ./35-roudi.sh) >/dev/null 2>&1; theia stop >/dev/null 2>&1; true'
if [ "$BUILD" = 1 ]; then
    cin '(cd ../contracts && artheia gen-fc-lib system/contracts/package.art --out src --proto-out proto --ns ara::contracts) &&
         artheia gen-fc-lib system/mavlink/package.art --out src --proto-out proto --ns ara::mavlink &&
         artheia gen-fc system/mavlink_tester/component.art --out apps --proto-out proto &&
         bazel build //apps/MavlinkTester/main:all' > "$RUN/build.log" 2>&1 || { tail -30 "$RUN/build.log"; exit 2; }
fi
cin 'artheia gen-manifest system/mavlink_tester/component.art manifest/mavlink/manifest.py && theia manifest rig &&
     theia install rig --machine central' > "$RUN/install.log" 2>&1 || { tail -30 "$RUN/install.log"; exit 2; }
grep -q "tcp:$GW:$PORT" "$PKG/install/central/config/app.json" || { echo "the endpoint is not in install/central/config/app.json" >&2; exit 2; }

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
cin "python3 -u test/node/node_sitl.py --fresh --sitl-ctl '$RUN/ctl'" 2>&1 | tee "$RUN/test.log"
RC=${PIPESTATUS[0]}
touch "$RUN/ctl/stop"; wait "$CTL_PID" 2>/dev/null
if [ "$RC" != 0 ]; then
    echo "--- supervisor.log (tail)"; cin 'tail -30 install/central/supervisor.log'
    echo "--- sitl.log (tail)"; tail -15 "$RUN/sitl.log"
fi
exit "$RC"
