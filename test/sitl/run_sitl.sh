#!/usr/bin/env bash
# run_sitl.sh: ArduRover SITL (skid steer) for the connector's test, then the test.
#   ARDUPILOT=DIR RUN=DIR [INSTANCE=N] [SPEEDUP=N] test/sitl/run_sitl.sh [--nocompass] [--keep] [-- <sitl_test args>]
# ARDUPILOT = an ArduPilot checkout with build/sitl/bin/ardurover (./waf configure --board sitl && ./waf rover).
# SITL_TEST = the test program (default: bazel-bin/test/sitl/sitl_test of this repository; built through the chariot
#   master: bazel build @chariot_vehicle//test/sitl:sitl_test). For test/cli/*.py also MAVCLI = the BENCH build
#   (@chariot_vehicle//cli:mavcli_bench): both suites stream RC overrides.
# --nocompass: the chair's sensor set (the ai64 board defaults: COMPASS_ENABLE 0, EK3_SRC1_YAW 8 = GPS-velocity yaw).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; PKG="$(cd "$HERE/../.." && pwd)"
: "${ARDUPILOT:?an ArduPilot checkout with build/sitl/bin/ardurover}"
: "${RUN:?a directory for this run (removed at the end without --keep)}"
: "${SPEEDUP:=1}"
: "${INSTANCE:=0}"            # SITL instance: its TCP ports are 5760 + 10 * INSTANCE (+2 for the second link)
NOCOMPASS=0; KEEP=0; ARGS=()
while [ $# -gt 0 ]; do case "$1" in --nocompass) NOCOMPASS=1;; --keep) KEEP=1;; --) shift; ARGS=("$@"); break;; *) ARGS+=("$1");; esac; shift; done
BIN="$ARDUPILOT/build/sitl/bin/ardurover"
[ -x "$BIN" ] || { echo "no $BIN" >&2; exit 2; }
TEST="${SITL_TEST:-$PKG/bazel-bin/test/sitl/sitl_test}"
[ -x "$TEST" ] || { echo "no $TEST (bazel build //test/sitl:sitl_test)" >&2; exit 2; }
mkdir -p "$RUN"; cd "$RUN"
D="$ARDUPILOT/Tools/autotest/default_params"
DEFAULTS="$D/rover.parm,$D/rover-skid.parm,$HERE/wc.parm"
[ "$NOCOMPASS" = 1 ] && DEFAULTS="$DEFAULTS,$HERE/wc-nocompass.parm"
"$BIN" -S --model rover-skid --speedup "$SPEEDUP" -I"$INSTANCE" --home 47.397742,8.545594,488,90 \
    --defaults "$DEFAULTS" > "$RUN/sitl.log" 2>&1 &
PID=$!
trap 'kill -CONT $PID 2>/dev/null; kill $PID 2>/dev/null; wait $PID 2>/dev/null; [ "$KEEP" = 1 ] || rm -rf "$RUN"' EXIT
sleep 1
kill -0 $PID || { cat "$RUN/sitl.log"; exit 2; }
set +e
"$TEST" --endpoint tcp:127.0.0.1:$((5760 + 10 * INSTANCE)) --gcs tcp:127.0.0.1:$((5762 + 10 * INSTANCE)) \
    --sitl-pid $PID $([ "$NOCOMPASS" = 1 ] && echo --nocompass) "${ARGS[@]}"
RC=$?
[ $RC -ne 0 ] && { echo "--- sitl.log (tail)"; tail -20 "$RUN/sitl.log"; }
exit $RC
