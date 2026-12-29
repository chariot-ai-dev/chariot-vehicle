# chariot-vehicle

MAVLink connector: the L2 side of the L1 vehicle boundary.

| | |
|---|---|
| Boundary | L2 vehicle connector |
| Governing docs | [CH-DES-001-vehicle-and-motion-control](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-001-vehicle-and-motion-control.md), [CH-SEC-001-security-architecture](https://github.com/chariot-ai-dev/chariot-docs/blob/main/security/CH-SEC-001-security-architecture.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | chariot_ws/packages/mavlink |
| Status | The MAVLink connector, migrated from the prototype; what has changed since is in [MIGRATION.md](MIGRATION.md). |

One process of the companion computer talks MAVLink 2 to ArduPilot (ArduRover) on the vehicle controller. It terminates the
protocol: the rest of the stack sees only the typed messages of `system.mavlink` and `system.contracts` (chariot-contracts).

## Layout

| Path | Purpose |
|---|---|
| `mavproto/` | the MAVLink 2 protocol library: frames, CRC, signing skipped on receive; `mav_msgs.hh` (generated), golden frames |
| `mavcore/` | `transport` (serial / RPMsg tty, TCP, UDP), `terminator`: link, vehicle state, command path, failsafe rules (no I/O, time injected), and `connector`, which joins the two for a reader and a control thread. No Theia |
| `system/vehicle/` | the nodes `MavCtrl` (0xD07D2601) and `MavLink` (0xD07D2602), package `system.vehicle` |
| `src/impl/` | the node implementations |
| `src/lib/`, `proto/` | generated from `system/vehicle/package.art` (`tools/gen_code.sh`), tracked, compared by CI |
| `cli/` | [mavcli](cli/README.md), the command line, and its bench-only build |
| `tools/` | generators: `gen_code.sh`, `gen_msgs.py` (`mav_msgs.hh` from the MAVLink definitions), `gen_golden.py` |
| `test/` | the test harness and the suites against the ArduRover simulator ([test/README.md](test/README.md)); board and HIL fixtures live in chariot-firmware |

## Build and test

Theia and chariot-contracts come from the source lock of the [chariot](https://github.com/chariot-ai-dev/chariot) master. In a master checkout:

```sh
bazel test @chariot_vehicle//...        # five tests: frame, terminator, transport, stop, and which mavcli can send an RC override
```

For work in this repository, write the overlay once: `../chariot/scripts/lock.py dev-flags --dev theia=<checkout> --dev chariot-contracts=<checkout> > .bazelrc.user`.
After a change of `system/vehicle/package.art`: `tools/gen_code.sh <chariot-contracts checkout>`.

## Rules

What the terminator enforces (`mavcore/terminator.hh`, `Config`, holds the values):

1. **Command freshness.** A gap of 300 ms or more in the commands is a stop: driving ends, HOLD and zero setpoints go out, and a new engage is needed. A command that comes later does not resume, even if it comes before the connector noticed the gap. A connector that itself stood still for 300 ms counts the same. After an engage the first command has 1 s; until then the setpoint is zero.
2. **Link.** No frame from the autopilot for 1.5 s, or no heartbeat for 3.5 s: the link is STALE, driving ends, zero setpoints and HOLD keep going out. After 5 s: DOWN. A byte channel that closes is DOWN at once. Nothing resumes when it returns.
3. **The companion computer falls silent** is the autopilot's side, not in this repository: ArduRover stops a GUIDED vehicle that gets no velocity for 3 s, the chair's firmware after 300 ms and with the brakes on ("The controller's side").
4. **Yield.** The mode left GUIDED or the vehicle disarmed without our request: stop sending setpoints (YIELDED). It counts when it is received, also during the handshake, and also if the next report takes it back. Only a release, then a new engage, leads back; a disengage does not.
5. **Arming** is explicit, sent once and never forced: IDLE, HOLD, link UP, attitude, fresh RC report, sticks neutral, no command to move. The conditions of an arm and of an engage are checked when they are asked for, again when the request leaves, and the engage's once more when it becomes active. A request that cannot leave within 500 ms is withdrawn.
6. **Sticks.** The operator's sticks moved while we drive or engage: yield and request HOLD. An RC or EKF report older than 1.5 s is unknown, not "fine".
7. **Limits.** Speed, yaw rate and their slopes are clamped here, whatever the command says.
8. **A stop overtakes motion.** Unsent frames leave in the order stop (HOLD, disarm), other requests, setpoint. There is one unsent setpoint, the latest; it expires after 100 ms, and never outlives its command. Whatever ends driving withdraws it, and a request replaces its unsent predecessor. A half-sent setpoint ends with a wrong checksum. What the kernel or the RPMsg ring has taken cannot be recalled.
9. **A new connection inherits nothing:** no parser residue, unread bytes, reports, requests or drive state. ESTOP and YIELDED stay latched, and if the autopilot returns in the GUIDED we had asked for, HOLD is requested.

Only heartbeats of system 1, component 1, a rover or boat, count as the autopilot's: ground stations and other vehicles do not.

## The controller's side

Figures that the connector and the chair's firmware must agree on. Whoever changes one changes both. The controller's age limit is the
firmware's `AP_HAL_ZEPHYR_MB_TARGET_TIMEOUT_MS`; plain ArduRover, and so the simulator, has 3 s and latches nothing.

| Figure | Here | Controller | Why |
|---|---|---|---|
| age that ends driving | command gap >= 300 ms (`cmd_fresh_ms`) | setpoint age > 300 ms in GUIDED | One rule on both sides. A setpoint may leave up to 300 ms after its command, so motion can last at most 600 ms after the last command, plus the channel's delay, if this computer dies right then |
| setpoint period | 50 ms, zeros included, while engaged | - | six in a controller's window; the connector must never be the reason for its timeout |
| setpoint lifetime in our queue | 100 ms | - | the controller dates a setpoint on arrival, so an old one must not arrive |
| GUIDED requests | one per engage, never repeated | refused while the brakes are latched, and for 2 s after a refused mode request | who asks for an engage must wait 2 s after a refusal; each earlier try starts the 2 s again |
| HOLD | at every stop, up to 3 times, 500 ms apart; each second while STALE | always accepted | HOLD out of GUIDED latches the brakes: only a person releases them |

## Behaviours to know

Taken over from the prototype and pinned by the `pinned_*` cases of `mavcore/terminator_test.cc`. They say what the
connector does, not what it should do. Whoever changes one changes its case in the same commit.

1. **An e-stop acts in every mode, MANUAL included.** It sends a forced disarm (`MAV_CMD_COMPONENT_ARM_DISARM`, magic 21196) and HOLD every 500 ms until a heartbeat shows the vehicle disarmed in HOLD.
2. **Disarm and SET_MODE (HOLD, GUIDED, MANUAL) are accepted while the passenger drives in MANUAL.** Disarm needs only a link that is not DOWN; a mode needs the link UP and the connector itself not driving. `arm` and `engage` do ask for HOLD.
3. **A stick yield requests HOLD itself,** up to three times. The connector learns the mode from the 1 Hz heartbeat, so a passenger who takes over with the stick and the mode switch at once can be put back from MANUAL into HOLD.
4. **A link that goes stale while driving** gets HOLD at once and again each second, with zero setpoints, until DOWN or until the channel closes. If the link returns still in GUIDED, HOLD is requested once more. If the connector was not driving, it sends nothing.
5. **No message imitates the passenger's input.** The nodes send heartbeats, `COMMAND_LONG` and velocity setpoints, never `RC_CHANNELS_OVERRIDE` or `MANUAL_CONTROL`. Only the bench build of mavcli can send an override.

### What arms, engages or releases

- **Nothing by itself.** The connector never arms, engages or releases without a request, and after a gap in the commands, a yield, a HOLD, a stale link or an e-stop nothing resumes.
- **Requests are not tied to a person.** `MAV_REQ_ARM`, `ENGAGE`, `RELEASE` and `SET_MODE` are taken from any process on the bus, by call (`MavCtlIf`) and by feed (`MavRequestFeed`). `source` is text for the log, not an authorisation. After an e-stop, `RELEASE` (once the autopilot shows disarmed in HOLD), `ARM` and `ENGAGE` lead back to driving with no person taking part.
- **The e-stop latch is in the memory of the process.** A restarted connector starts in IDLE.
- **mavcli** talks to the autopilot past these rules: `arm`, `arm --force`, `mode`, `param-set`. `arm --force` skips the autopilot's own arming checks.

### Gaps carried over

- `MavRefuse` in `system.mavlink` names 0 to 10; the connector also answers 11 (a report the rules need is stale).
- `EgoState.yaw_rate` is not filled, although the connector knows the value.
- An `AckermannCmd` with `path != 0` is dropped without a message (1 is raw throttle and brake; 3, the unicycle form, is dropped too).
- **`wheelbase` (0.6 m)** is not a measure of the chair. It turns a steering angle into a yaw rate, `omega = v * tan(steer) / wheelbase`, and must equal the wheelbase the *sender* used to compute the angle. On a differential-drive chair no physical length belongs there. At `v = 0` the yaw rate is always 0: an `AckermannCmd` cannot turn the chair in place; `MavDriveCmd` (v, omega) can.

## Repository rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.

## Licence and origin

Apache-2.0 ([LICENSE](LICENSE)), and [NOTICE](NOTICE) for the third-party part:

| What | Origin | Terms |
|---|---|---|
| `mavproto/mav_msgs.hh` | generated by our `tools/gen_msgs.py` from the MAVLink definitions, [ArduPilot/mavlink](https://github.com/ArduPilot/mavlink) `035ffa630d54de8e5fc0f4fafc32182287738819` (the commit the locked ArduPilot `1072915` uses) | MIT for generated output and messages (that repository's `COPYING`; text in NOTICE) |
| `mavproto/golden_frames.hh` | frames made by running [pymavlink](https://github.com/ArduPilot/pymavlink) (2.4.50 gives the same bytes) | the same |
| `src/lib/`, `proto/`, the frame of `src/impl/` | generated by [artheia](https://github.com/perotheia/artheia), with template text of [Theia](https://github.com/perotheia/theia) | Apache-2.0 |

Used and not copied: pymavlink (LGPL-3.0, to regenerate the test frames) and ArduPilot (GPL-3.0, the simulator and its default
parameter files, read from a checkout at run time). mavcli is linked with nlohmann/json (MIT) from Theia.

```sh
python3 tools/gen_msgs.py <ArduPilot/mavlink at 035ffa6>/message_definitions/v1.0 > mavproto/mav_msgs.hh
python3 tools/gen_golden.py > mavproto/golden_frames.hh        # a Python with pymavlink
```
