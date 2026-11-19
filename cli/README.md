# mavcli: MAVLink from the command line, without Python (mavcore)

One static binary (`cli/build_aarch64.sh` -> `cli/out/mavcli-aarch64`), one thread sleeping in poll(): no Python, no
busy loop. Every call prints JSON lines on stdout and ends with ONE result line:
`{"cmd": .., "ok": true|false, <fields>, "target": 1, "tx": .., "rx": .., "elapsed_s": .., "cpu_ms": .., "cpu_pct": ..}`.
Exit code: 0 ok, 1 failed / refused / timed out, 2 usage or endpoint error.

```
mavcli SUBCOMMAND [args] [--endpoint serial:/dev/ttyRPMSG0] [--sysid 255] [--compid 190] [--target SYS] [--timeout 5]
  wait-heartbeat                    -> mode, armed, system_status, type, autopilot
  param-get NAME                    -> name, value, type, index, count
  param-set NAME VALUE              -> name, old, new, type (in the parameter's own type; confirmed by its echo)
  mode NAME|NUMBER                  -> want, ack, mode, armed ... (MANUAL ACRO STEERING HOLD LOITER FOLLOW SIMPLE DOCK
                                       CIRCLE AUTO RTL SMART_RTL GUIDED; confirmed by the heartbeat)
  arm [--force] | disarm [--force]  -> ack, armed, reason (refusals: the STATUSTEXT, e.g. "Arm: Throttle (RC3) is not
                                       neutral"), statustext[]
  estop                             -> force-disarm + HOLD every 0.5 s until a heartbeat shows both (as the connector)
  rc-override CH=VAL,.. --for S [--rate 20] [--msgs A,B --max-rate HZ]
                                    -> sent, rate_hz, stream_cpu_pct, rc_channels_seen, rc_channels_matching, released;
                                       channels 1-18, 800-2200 us; afterwards the channels are released (3 frames);
                                       --msgs: those messages printed DURING the stream (the same link: the RPMsg tty
                                       cannot be shared by two processes), counts in the result
  monitor --for S [--msgs RC_CHANNELS,SERVO_OUTPUT_RAW,STATUSTEXT,HEARTBEAT,SYS_STATUS,ATTITUDE|ALL] [--max-rate 2]
          [--request HZ] [--quiet]  -> one line per message {"msg": .., fields.., "sysid", "t"}, at most max-rate per
                                       type (every STATUSTEXT); --request asks the autopilot for them (MESSAGE_INTERVAL)
                                       the result line: counts per message
```
## session: one process, one link, for scripts

`mavcli session [--msgs HEARTBEAT,STATUSTEXT,ATTITUDE,SYS_STATUS] [--max-rate 2] [--timeout 5]` reads commands as
JSON lines on stdin and writes JSON lines on stdout: first `{"session": true, "target": 1, ...}`, then each
command's result with its `id`, and the messages (`{"msg": ...}`, at most --max-rate per type, every STATUSTEXT);
at the end `{"session": false, "tx", "rx", "rc_sent", "counts", "cpu_ms", "elapsed_s"}`.
```
{"id":1,"cmd":"param-get","name":"CRUISE_SPEED"}          -> {"id":1,"ok":true,"value":3.0,"type":9,...}
{"id":2,"cmd":"param-set","name":"CRUISE_SPEED","value":1.5} -> old, new, type
{"id":3,"cmd":"mode","mode":"GUIDED"}                     -> ack, mode, armed (confirmed by the heartbeat)
{"id":4,"cmd":"arm"} / {"id":5,"cmd":"disarm","force":true} -> ack, armed, reason ("Arm: Throttle (RC3) is not neutral")
{"id":6,"cmd":"rc","ch":{"1":1500,"3":1900},"rate":20}    -> streams until the next rc command (applied at once)
{"id":7,"cmd":"rc","ch":null}                              -> stop sending (radio silent); sent
{"id":8,"cmd":"rc","ch":{"1":0,...},"release":true}        -> the release frames for those channels, then stop
{"id":9,"cmd":"interval","msg":"SERVO_OUTPUT_RAW","hz":4} -> ask the autopilot to stream it
{"id":10,"cmd":"estop"}  {"id":11,"cmd":"status"}  {"cmd":"quit"}
```
Queued commands run one at a time in order (each with an optional "timeout" in s); rc, status and quit act at
once, so an override stream keeps running while arm / mode / param commands execute. Closing stdin = quit after
the queue. Tested: `SITL_TEST=$PWD/test/cli/session_sitl.py INSTANCE=3 test/sitl/run_sitl.sh` (18 checks, also
the aarch64 binary under qemu).

Endpoints: `serial:DEV[:baud]` (the board: /dev/ttyRPMSG0), `tcp:IP:port`, `udp:port`, `udpout:IP:port` (numeric
IPs: a static binary resolves no host names). `--sysid 255` is ArduPilot's GCS id default (MAV_GCS_SYSID, formerly
SYSID_MYGCS): RC overrides are only taken from it. The link is exclusive on the RPMsg tty: do not run mavcli while the
WC connector (MavLink node) holds /dev/ttyRPMSG0.

Tested: `SITL_TEST=$PWD/test/cli/mavcli_sitl.py INSTANCE=3 test/sitl/run_sitl.sh` (ArduRover SITL, 23 checks, also
the aarch64 binary under qemu-aarch64-static). CPU on an x86 host: 0.12 % of a core while streaming overrides at 20 Hz.
