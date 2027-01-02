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
| `signals/` | the rules of the lamps and sounds ([README](signals/README.md)), without Theia, and their C interface for the simulators |
| `system/vehicle/` | the nodes `MavCtrl` (0xD07D2601), `MavLink` (0xD07D2602) and `ChairSignals` (0xD07D2603), package `system.vehicle` |
| `src/impl/` | the node implementations |
| `src/lib/`, `proto/` | generated from `system/vehicle/package.art` (`tools/gen_code.sh`), tracked, compared by CI |
| `cli/` | [mavcli](cli/README.md), the command line: it only reads; the builds for service and bench are separate targets |
| `tools/` | generators: `gen_code.sh`, `gen_msgs.py` (`mav_msgs.hh` from the MAVLink definitions), `gen_golden.py` |
| `test/` | the test harness and the suites against the ArduRover simulator ([test/README.md](test/README.md)); board and HIL fixtures live in chariot-firmware |

## Build and test

Theia and chariot-contracts come from the source lock of the [chariot](https://github.com/chariot-ai-dev/chariot) master. In a master checkout:

```sh
bazel test @chariot_vehicle//...        # frame, terminator, stop, input, transport; the nodes against a scripted autopilot
                                        # on a pseudo terminal; what each build of mavcli can send
```

For work in this repository, write the overlay once: `../chariot/scripts/lock.py dev-flags --dev theia=<checkout> --dev chariot-contracts=<checkout> > .bazelrc.user`.
After a change of `system/vehicle/package.art`: `tools/gen_code.sh <chariot-contracts checkout>`.

## Rules

What the terminator enforces (`mavcore/terminator.hh`, `Config`, holds the values):

1. **Command freshness.** A gap of 300 ms or more in the commands is a stop, also if the next command comes from inside a callback: driving ends, HOLD and zero setpoints go out, and a new engage is needed. A command that comes later does not resume, even if it comes before the connector noticed the gap. A connector that itself stood still for 300 ms counts the same. After an engage the first command has 1 s; until then the setpoint is zero. The age counts from when the publisher made the command (`ts_ms`, CLOCK_MONOTONIC of this computer). A command without a date, from the future, 300 ms old, or not newer than the last one of its feed is refused; one made before the engage took effect does not drive.
2. **Link.** No frame from the autopilot for 1.5 s, or no heartbeat for 3.5 s: the link is STALE and driving ends with HOLD (rule 9); without `ATTITUDE` it has ended after 1 s already (rule 6). After 5 s: DOWN. It is back (SYNC) with a heartbeat that is not older than 0.75 s by the time it was read: after a pause of this process the queue is full of old ones, and one pause is one break of the link. A byte channel that closes is DOWN at once. Nothing resumes when it returns.
3. **The companion computer falls silent** is the autopilot's side, not in this repository: ArduRover stops a GUIDED vehicle that gets no velocity for 3 s, the chair's firmware after 300 ms and with the brakes on ("The controller's side").
4. **Yield.** The mode left GUIDED or the vehicle disarmed without our request: stop sending setpoints (YIELDED). It counts when it is received, also during the handshake, and also if the next report takes it back. Only a release, then a new engage, leads back; a disengage does not.
5. **Arming** is explicit, sent once and never forced: IDLE, HOLD, link UP, no stop pending, attitude, fresh RC report, sticks neutral, no command to move. The conditions of an arm and of an engage are checked when they are asked for, again right before the request is written, and the engage's once more when it becomes active. A request that cannot leave within 500 ms is withdrawn.
6. **Reports the drive depends on.** The operator's sticks moved while we drive or engage: yield and request HOLD. The EKF without a position, or an autopilot in a failsafe (`CONDITION_LOST`), or an RC or EKF report older than 1.5 s, or no `ATTITUDE` for 1 s (without one a setpoint cannot be dated), or a stick channel without a value (`DATA_STALE`): driving ends with HOLD, and none of them lets an arm or engage through. Unknown is not "fine". Without any receiver the chair may drive; once one was heard, it must stay, until the connector restarts.
7. **Limits.** Speed and yaw rate are scaled by one factor, so a clamped command keeps its curve (`CLAMPED`). Their slopes are limited one by one, so while either is still catching up, the curve differs.
8. **One writer decides at the moment of writing.** Nothing is queued. Callers only change the state; one place (`Terminator::dispatch`) reads the clock, checks deadlines, conditions and the connection, and then picks the next frame: stops, zero, heartbeat, requests, setpoint. It judges again right before every single write (`Terminator::judge`), also of the rest of a half-sent frame, and after an interrupted write, which nothing below it repeats. What has been received meanwhile comes first: it can hold up or cancel motion, an arm or a mode, but never a stop, nor a frame that is in a stop's way. So no setpoint leaves whose command is 300 ms old. A half-sent frame that is no longer right ends with a wrong checksum: motion that ended or expired, a zero older than 100 ms, a request whose conditions are gone, a HOLD that must not go out any more (rule 9). What the kernel or the RPMsg ring has taken cannot be recalled. An accepted request that never left is reported (`WITHDRAWN`).
9. **A stop is a state, not a message.** There are three: forced disarm, HOLD, disarm. Once required, a stop stands until a heartbeat of the present connection, read after the stop had left, shows its effect; an e-stop needs disarmed and HOLD (or a MANUAL as below) in the same one. It survives a refusal, a lost link and a reopened channel, and nothing weaker or opposite replaces it. It is sent after 0, 0.5 and 1 s and then every second (`ACK_TIMEOUT` once, `MavHealth.stops`, `stop_tries`, `stop_age_ms`). Without a heartbeat it is sent for 10 s at most, since a link can fail in one direction; after that it still stands, and the next heartbeat decides whether it is sent again. **A forced disarm must not reach a chair that a person has taken since it was asked for.** For 10 s from the request it goes out in every mode. After that, and on every connection that is newer than the request, nothing is sent until a heartbeat of that connection has been read: MANUAL holds it back (`ACK_TIMEOUT`, "forced disarm not sent"), any other mode lets it go, for as long as that heartbeat is less than 1 s old. On a new connection within the 10 s it waits for the first heartbeat 1 s at most, because the link may fail in one direction. An e-stop that is asked for again after the 10 s is a new one. Until the effect is shown, arm, engage and every mode but HOLD are refused (`STOPPING`). **A person who takes over answers a HOLD and an ordinary disarm:** if a heartbeat shows MANUAL, which is also what the controller shows while the joystick drives, neither is repeated. Only a MANUAL read after the stop was asked for counts; an older one says how things were before it. A disarm asked for in MANUAL is sent once; if the chair stays armed, `ACK_TIMEOUT` says so. Only the forced disarm of an e-stop goes on, within the limits above: except for that, the person always has the chair. If the mode was MANUAL already when HOLD was asked for, that counts for the HOLD only once the autopilot has accepted one. An e-stop after a confirmed one is a new one. **A new connection inherits nothing else:** no parser residue, unread bytes, evidence that a stop has left, reports, requests or drive state; ESTOP and YIELDED stay latched. An autopilot that booted again counts the same.
10. **One feed drives.** `MavDriveCmd` and `AckermannCmd` are both commands. Whichever comes first after an engage drives until the drive ends; the other is refused. If the driving feed sends a current command that cannot be followed (not a number, steered beyond `steer_max`, `path` other than 0), the drive ends with HOLD. Every refused command is counted, and `CMD_REFUSED` tells the reason, at most once a second for each.
11. **Parameters** are checked at the start. If one is no number or out of range, the connector shows and stops the vehicle, but refuses to arm, to engage and every mode except HOLD (`MAV_REFUSE_CONFIG`, `MavHealth.config_error`). It does not guess what was meant: what it still does, it does with the default values of all parameters.
12. **Done is what a heartbeat shows.** An acknowledgement names only the command's number, so it may belong to an older one. For a stop it only puts the next try off by up to 1.1 s; one for something that has not left or was read before it left, or that is addressed to others, does not count. After a refused mode request the connector itself refuses an engage or a mode for 2.1 s (`TOO_SOON`), because the controller would start its 2 s again.
13. **The end of the process is a stop.** Before the nodes close the channel, HOLD is sent, within 200 ms. On TCP (a simulator) the channel then stays open for a moment more, or the simulator would drop that HOLD. A process that is killed cannot do that: then the controller's own limit stops the chair.
14. **The byte channel.** A terminal that has hung up is closed after its last bytes, one that is only quiet is not; the device is opened at most once a second. A `serial:` endpoint with a baud rate must take its settings, or it does not open; without one (RPMsg) they are best effort. The beginning of a frame that does not end within 400 ms is given up, so that it does not hold back the good frames behind it, and those keep the time at which they were read. Position and attitude with the same time of the autopilot's clock as before are the same sample, not a fresher one. Lost frames are counted in the autopilot's sequence, whoever is heard first; a repeated or late number or a restart is no loss.

Only heartbeats of system 1, component 1, a rover or boat, count as the autopilot's: ground stations and other vehicles do not.

`MavState` marks what is unknown: numbers are NaN, `battery_pct` is -1, the mode is "UNKNOWN". `samples` says which reports have come on this connection and the `*_age_ms` fields how old each is. `EgoState` goes out only while position and attitude are fresh and of the same moment.

### The dated pose

`PoseOdom` (`system.drive`) goes out beside every `EgoState`: the same estimate, on this computer's `CLOCK_MONOTONIC` and without jumps.

- **Clock** (`mavcore/clock_map.hh`). The connector asks with `TIMESYNC`, five times quickly and then once a second, behind everything else it
  sends. Question and answer, and every dated report, bound the offset between the two clocks from both sides; `clock_err_ms` is half
  of what is left open. A controller that does not answer leaves one side open: its shortest delay is then assumed to be 30 ms at most. No
  rule of this connector depends on it.
- **Epoch.** A controller that started again, or 0.5 s without a position, begins a new odometry frame. So does a start of this process.
- **Jumps** (`mavcore/odometry.hh`). From sample to sample the pose goes the way speed and turn rate explain, and up to 0.10 m/s and 0.05 rad/s
  of correction. The rest stays in the offset between the frames and grows `sigma_xy` and `sigma_heading` for a second. The fixed
  part of both is assumed, not measured.
- Without a position there is no pose, and while the clock is not known there is none either.

### The rider's stick

`StickState` (`system.drive`) is what the controller says about the stick: link, button, deflection, who drives and whether the parking brake is closed. The controller sends it as `NAMED_VALUE_INT "STICK"`, one word of 32 bits (`mavcore/stick.hh`), 20 times a second and at every change. `MavCtrl` sends each report on, and 10 times a second says so if nothing is heard.

- Whether the chair stands comes as `NAMED_VALUE_INT "STANDS"`, 0 or 1. While it does, `PoseOdom` keeps its place and reports speed 0; when the chair moves again it goes on from there without a jump. How the controller decides it, and what it cannot see, is in the firmware's `AP_HAL_Zephyr/README.md`. Older firmware does not send it: `PoseOdom` then follows the estimate as before, and the log says so once on each connection.
- The state of the parking brake comes from every such word, so it is right again at once after this connector restarts.
- 250 ms without a word, a word that cannot be, or a controller clock that is not known yet: no link, brake closed, driver unknown. Never the last good value.
- With the one button the rider can start self-driving himself; the controller is then in GUIDED before anyone here asked. `engage` takes that over, and only while the word is fresh, says "self" and the brake is open. Every other GUIDED is refused as before.
- After the rider took over, the drive here is `YIELDED`. The arbiter must release and engage again when the driver becomes "self", within 5 s, or the controller stops.

## The controller's side

Figures that the connector and the chair's firmware must agree on. Whoever changes one changes both. The controller's age limit is the
firmware's `AP_HAL_ZEPHYR_MB_TARGET_TIMEOUT_MS`; plain ArduRover, and so the simulator, has 3 s and latches nothing. Check the image: the 300 ms and the latch
are in the firmware only once chariot-firmware's build lock (`build/inputs.lock`) names an ArduPilot that has them.

| Figure | Here | Controller | Why |
|---|---|---|---|
| age that ends driving | command gap >= 300 ms (`cmd_fresh_ms`) | setpoint age > 300 ms in GUIDED | one rule on both sides |
| setpoint period | 50 ms, zeros included, while engaged | - | six in a controller's window; the connector must never be the reason for its timeout |
| zeros after a stop | every 50 ms, until HOLD is shown, at most until 500 ms after it was sent | each one starts the controller's age limit again | a zero stops the chair even if HOLD is lost, but an endless row of them keeps the controller from braking by itself |
| HOLD | at every stop, repeated until shown, or until a person has taken over (rule 9) | always accepted | HOLD out of GUIDED latches the brakes: only a person releases them |
| GUIDED requests | one per engage, never repeated; none for 2.1 s after a refusal | refused while the brakes are latched, and for 2 s after a refused mode request | see rule 12 |
| release of the brakes | `RELEASE_NEEDED`: "use the release switch, then engage within 30 s"; `MavState.parking_brake` | after any stop only a person, by the radio's switch or at the joystick; valid for 30 s | the connector knows it from status texts, which can get lost: it shows it and decides nothing with it |

### From the last command to the stop

If this computer dies right after a setpoint, these times add up:

| Part | Length |
|---|---|
| from when the command was made until the controller drops it | 300 ms by the controller's clock, wherever the setpoint was held up |
| the controller's next look at the age | up to 20 ms (50 Hz) |
| the bridge, and until the brakes hold | to be measured on the chair |

So 320 ms from the command to the start of the stop, 0.32 m at 1 m/s, with a controller that obeys the date (next section); it used to be about 620 ms, and no bound. If the connector lives and
only the commands stop, HOLD goes out at 300 ms.

**Plain ArduRover ignores the date.** It counts from when it processes the setpoint, and for 3 s. There a setpoint that was held up looks new, so there is
no bound: the command's 300 ms, whatever the channel holds up, and 3 s add up. A setpoint without a date drives there like any other. The simulator
suites run on it and prove nothing about the date.

### The date in a setpoint

`SET_POSITION_TARGET_LOCAL_NED.time_boot_ms` holds the time at which the **command** was made, not when it was sent, in the **controller's own
clock** (its `time_boot_ms`). The connector echoes that clock from `ATTITUDE`:

`T = stamp + (made - received)`

`stamp` is the controller's time in an `ATTITUDE`, `received` when this computer read it, `made` when the command was made, both on this computer's
monotonic clock. Of the messages read less than 1 s ago the one with the largest `stamp - received` counts: it was held up least, so telemetry that comes in bursts does not make commands look old. All of it is 32-bit
arithmetic, so the wrap after 49.7 days needs no case of its own.

- **Never younger than the truth.** Every message was stamped before it was read, so a delay on either way makes the command older. What is left is how much the two clocks drift apart within a second, far below the 20 ms the controller allows.
- **No date, no motion:** without an `ATTITUDE` of this connection that is younger than 1 s the drive ends with HOLD (`DATA_STALE`), and no engage begins. Only the zeros after a stop still go out then, with 0: the controller refuses them, plain ArduRover takes them, and HOLD does the work. A `T` that is exactly 0 is sent as 1.
- **A zero without a command** (after an engage, after a stop) is dated now, the same way.
- **The messages belong to one connection.** A new one starts without any, and so does a controller whose clock steps back: it started again.
- `hz_attitude` is 25. With 0 the chair does not drive, and below 2 it would stop again and again.

The receiver refuses a date of 0, one more than 300 ms old and one more than 20 ms ahead, and in every cycle judges the age of the setpoint **in force** from the
same date. A date may step back by less than 300 ms: a zero is dated now, and the command after it may have been made before.

## Behaviours to know

Taken over from the prototype and pinned by the `pinned_*` cases of `mavcore/terminator_test.cc`. They say what the
connector does, not what it should do. Whoever changes one changes its case in the same commit.

1. **An e-stop acts in every mode, MANUAL included.** It sends a forced disarm (`MAV_CMD_COMPONENT_ARM_DISARM`, magic 21196) and HOLD until a heartbeat shows the vehicle disarmed and stopped (rule 9). A passenger who goes back to MANUAL within 10 s keeps the mode, but is disarmed. After 10 s, or on a new connection, the chair is not disarmed under a person in MANUAL; the e-stop still stands, and acts when the mode is another one.
2. **Disarm and SET_MODE (HOLD, GUIDED, MANUAL) are accepted while the passenger drives in MANUAL.** Disarm needs only a link that is not DOWN; a mode needs the link UP and the connector itself not driving. `arm` and `engage` do ask for HOLD.
3. **A stick yield requests HOLD itself,** until a heartbeat shows that GUIDED has ended. The connector learns the mode from the 1 Hz heartbeat, so a passenger who takes over with the stick and the mode switch at once can be put back from MANUAL into HOLD.
4. **A link that goes stale while driving** gets HOLD at once and then for at most 10 s after the last heartbeat, also when it is DOWN. If the connector was not driving, it sends nothing.
5. **No message imitates the passenger's input.** The nodes send heartbeats, `COMMAND_LONG` and velocity setpoints, never `RC_CHANNELS_OVERRIDE` or `MANUAL_CONTROL`. Only the bench build of mavcli can send an override.

### Operating notes

- **Stopping, updating or restarting the connector while it drives sets the brakes.** Somebody has to be at the chair to release them, with the radio's release switch or at the joystick. Do it at a standstill, not engaged. The same holds for a restart of this computer.
- **After any stop:** use the release switch, then engage within 30 s (`RELEASE_NEEDED`). After a refused engage wait 2 s.
- **There is no planned wait.** The chair never crosses a road by itself. The controller parks a GUIDED that stands at zero speed for more than 5 s; the connector then sees HOLD and yields, and going on takes a person's release and a new engage.
- **`MavHealth.stops` not 0** for longer than a few seconds: the autopilot has not shown the stop. Without a heartbeat nothing more is sent after 10 s, nor a forced disarm to a chair in MANUAL. Look at the chair, not at the screen.
- **RC overrides** (`mavcli_bench`) move only a plain ArduRover, so the simulator. The chair's controller takes no motion from them.

### What arms, engages or releases

- **Nothing by itself.** The connector never arms, engages or releases without a request, and after a gap in the commands, a yield, a HOLD, a stale link or an e-stop nothing resumes.
- **Requests are not tied to a person.** `MAV_REQ_ARM`, `ENGAGE`, `RELEASE` and `SET_MODE` are taken from any process on the bus, by call (`MavCtlIf`) and by feed (`MavRequestFeed`). `source` is text for the log, not an authorisation. After an e-stop, `RELEASE` (once the autopilot shows disarmed in HOLD), `ARM` and `ENGAGE` lead back to driving with no person taking part.
- **The e-stop latch is in the memory of the process.** A restarted connector starts in IDLE.
- **mavcli** in an image only reads. `mavcli_service` (`arm`, `disarm`, `mode`, `param-set`, `estop`) and `mavcli_bench` (also forced, and RC overrides) talk to the autopilot past these rules; no product target can depend on them.

### AckermannCmd

- **It must be dated:** `ts_ms` 0 is refused.
- **Only `path` 0** (speed and steering angle) is followed. 1 is raw throttle and brake; 3 is the unicycle form, for which `MavDriveCmd` is the message here.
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
