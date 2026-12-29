# Migration record

## 2026-12-29: the MAVLink connector from chariot_ws@7a03231

| Field | Content |
|---|---|
| Source | perotheia-packages/chariot_ws, branch `main`, `7a032319d196cffa8bcfb4542c75ab69f1feb43d`, path `packages/mavlink`. |
| Destination | `mavproto/`, `mavcore/`, `src/impl/`, `system/vehicle/package.art`, `cli/`, `tools/`, `test/`. |
| Split method | One `git filter-repo` pass on a fresh clone of `main`, 10 commits kept, merged with `--allow-unrelated-histories`. Authors and dates are unchanged. In the messages the subject (made neutral where it named people, hosts or results) and the `Co-Authored-By` lines are kept, the bodies dropped. A private address and host paths in the files are replaced through the history. Rules and old-to-new map (the kept commits): [`.paths`](docs/migration/chariot_ws-7a03231-mavlink.paths), [`.replace-text`](docs/migration/chariot_ws-7a03231-mavlink.replace-text), [`.commit-callback.py`](docs/migration/chariot_ws-7a03231-mavlink.commit-callback.py), [`.commit-map`](docs/migration/chariot_ws-7a03231-mavlink.commit-map). |
| Cut | The messages of `system/mavlink/package.art`: they are `system.mavlink` in chariot-contracts (cc91764). The nodes became the package `system.vehicle`. |
| Went elsewhere | The composition of the two nodes for tests (`system/mavlink_tester`): the chariot master. The chair plant as the simulator's physics (`MODEL=chair` of the node suite): chariot-workbench; the runner keeps the hooks `SITL_ARGS`, `SITL_PARM`, `PHYS_CMD`. Board fixtures: chariot-firmware. |
| Left behind | Built binaries, developer configuration of the prototype workspace, its deployment and manifest scaffold, generated code. |
| Changed | Module `mavlink` -> `chariot_vehicle`; C++ namespace of the nodes `ara::mavlink` -> `ara::vehicle` (artheia derives it from the package name); targets `mavlink_*` -> `vehicle_*`. `rc-override` and the session command `rc` of mavcli are compiled only into the bench target. nlohmann/json comes from Theia, not from the host. The suites take every path from the environment. `mavproto/` and `mavcore/` code is verbatim, comments apart; the node handlers are verbatim, the namespace apart. |
| Compatibility | Node names, TIPC addresses (0xD07D2601, 0xD07D2602), ports, parameters and defaults unchanged. The messages are the contracts', byte-identical on the wire. The generated code is the same with artheia `7f78e98` and `3c8e4a3` (the Theia pin's). |
| Tests | The three unit tests of the prototype, with 9 `pinned_*` cases for the behaviours the README lists, and `//cli:rc_override_test`. `mavproto/mav_msgs.hh` and `golden_frames.hh` regenerate byte for byte from the origins in the README. The simulator suites are listed in [test/README.md](test/README.md). |
| Licence | Project-owned; no licence file in the source. Apache-2.0 here. Third-party part: [NOTICE](NOTICE) and README, "Licence and origin". |
| Secrets and privacy | Every blob, path, commit message and identity added by this import: no keys, tokens, passwords, private addresses, host names, home or data paths, or binaries. Each pattern was first shown to find a planted example. The commits keep the prototype's author identity, as in the earlier imports. |
| Archive pointer | perotheia-packages/chariot_ws stays as is until migration acceptance. |

Open, carried over unchanged: see README, "Behaviours to know".

## Behaviour changed since the import

One entry per changed behaviour, with the unit test that records it.

### 2026-12-29: stops and authority

| Before | Now | Reason | Tests |
|---|---|---|---|
| No command for 300 ms: ramp to zero, still engaged. For 1 s: HOLD. A command within the second moved the chair again (`CMD_STALE`, ZEROING) | A gap of 300 ms or more ends driving with HOLD (`CMD_HOLD`, value = the gap). `CMD_STALE` and ZEROING no longer occur. `cmd_hold_ms` is gone; `first_cmd_ms` (1 s) bounds the wait for the first command after an engage | Owner's rule: a gap is a stop, never an automatic resume; the controller has the same limit | `rule1_no_command_for_300_ms_is_hold` (was `rule1_stale_command_zero_then_hold`), `rule1_a_shorter_gap_drives_on` (was `rule1_short_gap_recovers`), `old_and_repeated_sequence_numbers_are_dropped`, `a_command_gap_of_300_ms_is_a_stop` |
| A late command hid the gap before it; a paused connector drove on | Deadlines are settled before new data counts. 300 ms without a tick ends driving. Reports are dated when they are read | A gap must not disappear because its end arrived | `a_paused_connector_does_not_drive_on`, `a_pause_counts_although_commands_seem_to_flow`, `data_carries_the_time_it_was_read`, `a_link_gap_is_noticed_although_the_link_is_back` |
| Unsent setpoints queued up to 2 KiB and left before a stop, or instead of it | Rule 8 | The controller dates a setpoint on arrival: an old one is a new order | `estop_after_a_blocked_channel_is_the_first_thing_that_leaves`, `every_end_of_driving_drops_the_motion_that_has_not_left`, `a_setpoint_expires_in_the_queue`, `a_setpoint_never_outlives_its_command`, `a_half_sent_setpoint_is_not_valid_after_a_stop`, `a_superseded_request_never_leaves`, `outbox_*` |
| A request's repetitions ran out while the channel was blocked | They count from when the request has left | A HOLD that never left was reported as unanswered and given up | `a_stop_waits_for_the_channel_and_is_not_used_up` |
| A reopened channel went on as ACTIVE. A closed one became STALE after 1.5 s and DOWN after 5 s | Rule 9. `LINK_STALE` and `LINK_DOWN` come at once, together | The vehicle on the new connection is not known to be the one we were driving | `a_reopened_channel_does_not_drive_on`, `a_connection_replaced_within_one_tick_is_noticed`, `bytes_requests_and_samples_of_the_old_connection_are_gone`, `an_unconfirmed_estop_goes_out_on_the_new_connection`, `a_hold_that_was_not_answered_is_asked_again_on_the_new_connection` |
| Reports heard while the link was DOWN counted for the next engage | They do not | The same | `reports_heard_while_the_link_was_down_do_not_count` |
| A disarm request left the drive active until a heartbeat showed it | It ends driving at once, with HOLD, since the autopilot may refuse the disarm. An engage needs a later heartbeat that shows armed | Who asks for a disarm does not want another setpoint | `disarm_ends_driving_at_once`, `disarm_during_the_handshake_cancels_it`, `engage_after_disarm_needs_a_heartbeat_that_shows_armed`, `engage_after_our_own_mode_change_needs_a_heartbeat_that_shows_hold` |
| Arm and GUIDED left under conditions checked earlier | Checked again when they leave and when the engage becomes active. Withdrawn: `ACK_TIMEOUT` or `ENGAGE_FAILED` with the refusal in `value` and text | The conditions may have ended meanwhile | `conditions_are_checked_again_when_a_request_leaves`, `conditions_are_checked_again_at_activation` |
| A takeover counted if it was still there at the next tick, and not during the handshake | It counts on receipt, in both | A short grip of the stick is a takeover | `a_takeover_counts_even_if_it_is_over_in_the_same_batch`, `a_takeover_during_the_handshake_ends_it` |
| A disengage cleared YIELDED | Only RELEASE does | Rule 4 | `only_release_ends_a_yield` |

The `pinned_*` cases still pass; `pinned_stale_link_hold_is_repeated_each_second_until_down` now also checks the second.

### 2026-12-29: inputs, answers and what is shown

Needs chariot-contracts with `MavState.samples` and `AckermannCmd.ts_ms`. The terminator's cases are in `mavcore/input_test.cc`, the node's in `src/impl/node_test.cc`.

| Before | Now | Reason | Tests |
|---|---|---|---|
| The EKF's position and the autopilot's failsafe were checked for an engage, not while driving | Losing one ends driving with HOLD (`CONDITION_LOST`), on receipt. A failsafe also refuses an engage | The conditions of an engage hold for the whole drive | `an_ekf_without_a_position_ends_driving_on_receipt`, `a_failsafe_status_ends_driving_and_refuses_an_engage` |
| A stick channel without a value counted as neutral, and so did a receiver that had gone | Unknown: no arm, no engage, and driving ends (`DATA_STALE`) | Unknown is not neutral | `a_stick_channel_without_a_value_is_unknown_not_neutral`, `a_receiver_that_goes_away_is_missed_and_none_at_all_is_not` |
| An old RC or EKF report ended driving only if other frames had come within 500 ms | Always | A report's age does not depend on others | `reports_expire_although_the_link_is_quiet` |
| Any ACK with the command's number was the answer; IN_PROGRESS too | Only one addressed to us or to nobody; IN_PROGRESS extends the wait, up to 3 s. A HOLD or disarm is done when a later heartbeat shows it. Stream requests go one at a time | An ACK names only the command | `a_hold_is_done_when_a_heartbeat_shows_it`, `a_hold_is_not_repeated_over_someone_elses_mode`, `a_disarm_is_done_when_a_heartbeat_shows_it`, `in_progress_extends_the_wait_and_not_for_ever`, `stream_requests_are_asked_one_at_a_time`, `a_refusal_that_was_not_for_this_guided_still_ends_in_hold`, `answers_to_others_are_not_ours` |
| A frame that the kernel refused counted as sent. A withdrawn request was not reported | Not sent, tried again after 100 ms. `WITHDRAWN`, `MavHealth.tx_withdrawn` | No OK for what never left | `what_the_kernel_refuses_is_not_sent`, `a_request_that_never_left_is_reported` |
| A command counted from its arrival. Order by `seq` alone, with exceptions for restarts; `AckermannCmd` had no date | It counts from its `ts_ms`, order by `ts_ms`, then `seq`. Undated, expired, future and repeated commands are refused (`CMD_REFUSED`) | A late command is an old one | `a_command_counts_from_when_it_was_made`, `a_late_command_does_not_look_like_a_new_one`, `a_command_from_before_the_engage_does_not_drive` |
| Two feeds: the last command won | Rule 10 | Two publishers must not take turns | `one_feed_drives_and_the_other_is_refused_visibly` |
| NaN, or `path` other than 0: ignored in silence, the drive ran on until the gap | Refused with an event; from the driving feed it ends the drive at once | A stop on path 3 must be a stop | `an_invalid_or_unsupported_command_of_the_driving_feed_ends_the_drive` |
| Any steering angle, `tan` near 90 degrees included | `steer_max`, 1.2 rad | A sign change of `tan` turns the chair the other way | `a_steering_angle_outside_the_limit_is_no_command` |
| Speed and yaw rate clamped one by one. `CLAMPED` was not sent | One factor for both; `CLAMPED` once per episode | The path keeps its curvature | `a_clamped_command_keeps_its_curvature`, `commands_are_clamped_and_keep_their_curvature` |
| A bad parameter became 0 or was cut off | Rule 11 | A typing error must not become a limit | `parameters_that_cannot_be_used_are_named`, `with_wrong_parameters_it_shows_and_stops_but_does_not_move`, `wrong_parameters_are_refused_by_the_node` |
| Samples that are not numbers, late ones and those of the boot before were taken | Dropped; another boot is a new connection. After DOWN nothing is left but the last mode and armed state | Old is not valid | `samples_that_are_not_numbers_do_not_count`, `a_late_sample_is_dropped_and_a_wrapped_clock_goes_on`, `an_autopilot_that_booted_again_inherits_nothing`, `a_lost_link_leaves_no_samples` |
| EgoState joined any position with any attitude; `yaw_rate` was 0 | Both within 100 ms of each other by the autopilot's clock; `yaw_rate` filled | A pose is one moment | `position_and_attitude_of_different_moments_are_no_ego`, `what_the_nodes_publish` |
| Unknown values were published as 0, 65.5 V, -0.01 A or HDOP -1 | NaN, with ages and `samples` | A zero looks like a measurement | `what_the_autopilot_does_not_know_is_not_a_number`, `what_the_nodes_publish` |
| The end of the process closed the channel | Rule 13 | The controller learned of it only by its timeout | `the_end_of_the_process_stops_the_chair` |
| `mavcli` could arm, disarm, set modes and parameters, and e-stop. Its `estop` sent nothing if the last heartbeat showed HOLD and disarmed | `mavcli` only reads, as system 254; the rest is in `mavcli_service` and `mavcli_bench`. `estop` is sent at least once | No second path beside the connector | `//cli:builds_test` (was `rc_override_test`) |

Cases that changed: `pinned_stale_data_is_refusal_eleven` also fixes 12 and the new events. `commands_are_clamped` is now `commands_are_clamped_and_keep_their_curvature`; `old_and_repeated_sequence_numbers_are_dropped` is now `old_and_repeated_commands_are_dropped`; `sequence_numbers_restart_wrap_and_two_feeds` is now `a_restarted_or_wrapped_publisher_drives_on`, because the date orders the commands and the feeds no longer alternate.
