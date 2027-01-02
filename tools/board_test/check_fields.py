#!/usr/bin/env python3
"""board_test.cc reads and writes protobuf by field numbers of its own, because some of its messages belong to repositories that this
one may not depend on. This compares them with the .proto files.  check_fields.py PROTO-FILE...   (mavlink, contracts, signals, wc,
supervisor). Exit status 0: all are as in board_test.cc."""
import re
import sys
from pathlib import Path

WANT = {
    "system_mavlink_MavState": "mode=4 mode_name=5 armed=6 system_status=7 ekf_flags=8 ekf_position_ok=9 gps_fix=21 gps_sats=22 rc_channels=30 "
                               "rc=31 heartbeat_age_ms=36 parking_brake=44",
    "system_mavlink_MavHealth": "link=2 drive=3 rx_frames=6 rx_crc_errors=7 rx_seq_gaps=8 stops=23",
    "system_mavlink_MavEvent": "kind=2 text=6",
    "system_mavlink_MavRequest": "kind=1 mode=2 source=3",
    "system_mavlink_MavReply": "refuse=1 reason=2",
    "system_contracts_EgoState": "x=5 y=6 heading=8 speed=9",
    "system_signals_SignalState": "stop=5 why=13",
    "system_wc_WcModeState": "mode=2",
    "system_wc_WcRequest": "kind=1 source=2",
    "system_wc_WcReply": "ok=1 reason=2",
    "system_wc_WcTrajCmd": "profile=1 v_cruise=2 radius=3 length=4",
    "system_wc_WcTrajStatus": "ok=1 done=6",
    "system_supervisor_PgJoinReq": "node_name=1 pid=2 group_name=3 join=4",
    "system_supervisor_PgJoinReply": "status=1 group_type=2 instance=3",
    "system_supervisor_PgLeaveReq": "node_name=1 group_name=2 group_type=3 instance=4",
    "system_supervisor_HeartbeatReport": "node_name=1 pid=2 seq=3 monotonic_ns=4",
}
ENUMS = {"MAV_LINK_UP": 2, "MAV_BRAKE_SET": 1, "MAV_BRAKE_RELEASED": 2, "MAV_EV_STATUSTEXT": 17, "MAV_REQ_SET_MODE": 1, "MAV_REQ_ARM": 2,
         "MAV_REQ_DISARM": 3, "MAV_REQ_ESTOP": 6, "WC_MANUAL": 0, "WC_ENGAGING": 1, "WC_AUTO": 2, "WC_OVERRIDE": 3, "WC_ESTOP": 4,
         "WC_REQ_ENGAGE": 1, "WC_REQ_DISENGAGE": 2, "WC_REQ_RELEASE": 4}

if len(sys.argv) < 2:
    sys.exit(__doc__)
have, enums, bad = {}, {}, 0
for f in sys.argv[1:]:
    text = re.sub(r"//[^\n]*", "", Path(f).read_text())
    package = re.search(r"^package\s+([\w.]+)\s*;", text, re.M)[1]
    for name, body in re.findall(r"^message\s+(\w+)\s*\{(.*?)^\}", text, re.M | re.S):
        have[package + "_" + name] = dict(re.findall(r"(\w+)\s*=\s*(\d+)", body))
    for body in re.findall(r"^enum\s+\w+\s*\{(.*?)^\}", text, re.M | re.S):
        enums.update(re.findall(r"^\s*\w+?_((?:MAV|WC)_\w+)\s*=\s*(\d+)", body, re.M))
for m, fields in WANT.items():
    for field, n in (x.split("=") for x in fields.split()):
        if have.get(m, {}).get(field) != n:
            bad += 1
            print("%s.%s: %s here, %s there" % (m, field, n, have.get(m, {}).get(field)))
for e, n in ENUMS.items():
    if enums.get(e) != str(n):
        bad += 1
        print("%s: %d here, %s there" % (e, n, enums.get(e)))
print("%d messages, %d values, %d differ" % (len(WANT), len(ENUMS), bad))
sys.exit(bad != 0)
