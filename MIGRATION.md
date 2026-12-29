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
| Unsent setpoints queued up to 2 KiB and left before a stop, or instead of it | Rule 8: no queue, one writer | The controller dates a setpoint on arrival: an old one is a new order | `estop_after_a_blocked_channel_is_the_first_thing_that_leaves`, `every_end_of_driving_drops_the_motion_that_has_not_left`, `a_setpoint_is_made_when_it_can_leave`, `a_setpoint_never_outlives_its_command`, `a_half_sent_setpoint_is_not_valid_after_a_stop`, `a_superseded_request_never_leaves`, `put_*`, `a_frame_that_has_begun_ends_first_and_can_be_spoilt`, `a_pause_inside_a_tick_does_not_let_old_motion_out`, `half_a_setpoint_is_judged_again_after_every_piece`, `a_heartbeat_does_not_carry_an_arm_past_a_takeover`, `a_takeover_that_arrives_during_a_tick_comes_first`, `a_pause_in_the_ticks_own_callback_counts`, `half_a_setpoint_is_no_younger_for_a_newer_command` |
| A request's repetitions ran out while the channel was blocked | They count from when the request has left | A HOLD that never left was reported as unanswered and given up | `a_stop_waits_for_the_channel_and_is_not_used_up` |
| A reopened channel went on as ACTIVE. A closed one became STALE after 1.5 s and DOWN after 5 s | Rule 9. `LINK_STALE` and `LINK_DOWN` come at once, together | The vehicle on the new connection is not known to be the one we were driving | `a_reopened_channel_does_not_drive_on`, `a_connection_replaced_within_one_tick_is_noticed`, `bytes_requests_and_samples_of_the_old_connection_are_gone`, `an_unconfirmed_estop_goes_out_on_the_new_connection`, `a_hold_that_was_not_answered_is_asked_again_on_the_new_connection` |
| Any heartbeat opened the link, also one that had waited in the queue: after a pause LINK_STALE and LINK_SYNC came once for each | Only one read at most 0.75 s ago (`stale_ms` / 2) | One pause is one break; flapping events mislead | `one_pause_is_one_break_of_the_link`, `an_old_heartbeat_does_not_open_the_link` |
| Reports heard while the link was DOWN counted for the next engage | They do not | The same | `reports_heard_while_the_link_was_down_do_not_count` |
| A disarm request left the drive active until a heartbeat showed it | It ends driving at once, with HOLD, since the autopilot may refuse the disarm. The disarm stands until a heartbeat shows it; arm and engage wait for that | Who asks for a disarm does not want another setpoint | `disarm_ends_driving_at_once`, `disarm_during_the_handshake_cancels_it`, `a_disarm_stands_until_it_is_shown`, `engage_after_our_own_mode_change_needs_a_heartbeat_that_shows_hold` |
| Arm and GUIDED left under conditions checked earlier | Checked again when they leave and when the engage becomes active. Withdrawn: `ACK_TIMEOUT` or `ENGAGE_FAILED` with the refusal in `value` and text | The conditions may have ended meanwhile | `conditions_are_checked_again_when_a_request_leaves`, `conditions_are_checked_again_at_activation` |
| A takeover counted if it was still there at the next tick, and not during the handshake | It counts on receipt, in both | A short grip of the stick is a takeover | `a_takeover_counts_even_if_it_is_over_in_the_same_batch`, `a_takeover_during_the_handshake_ends_it` |
| A disengage cleared YIELDED | Only RELEASE does | Rule 4 | `only_release_ends_a_yield` |

| A stop was a request with three tries (e-stop: until confirmed). A lost link, a refusal, a later request or an old report ended it | Rule 9: it stands until its effect is shown, and is sent every second, without a heartbeat for 10 s at most. A person in MANUAL answers a HOLD and an ordinary disarm, not a forced one. `STOPPING` | A stop that can get lost is none | `nothing_weaker_replaces_an_estop`, `half_a_hold_is_still_right_when_an_estop_comes`, `a_stop_does_not_wait_for_what_is_unread`, `a_report_read_while_the_stop_was_being_written_is_no_proof`, `on_a_narrow_channel_every_stop_makes_progress`, `a_stop_goes_before_whatever_else_is_due`, `a_stop_that_the_channel_refuses_is_tried_again`, `a_stop_does_not_need_to_hear_the_autopilot`, `only_the_connection_that_is_there_confirms_a_stop`, `only_a_report_from_after_it_had_left_confirms_a_stop`, `an_estop_after_a_confirmed_one_is_a_new_stop`, `an_ack_for_what_has_not_left_counts_for_nothing`, `nothing_opposite_replaces_a_stop`, `a_hold_without_effect_is_asked_for_without_end`, `a_stop_is_not_sent_into_silence_for_ever`, `an_estop_that_never_left_is_not_given_up`, `a_person_in_manual_answers_a_hold_but_no_forced_disarm`, `a_person_in_manual_answers_an_ordinary_disarm`, `a_hold_asked_for_in_manual_is_not_answered_by_that_manual`, `a_stop_gets_through_to_a_parser_that_still_holds_half_a_frame` |
| Zeros as long as HOLD was unanswered or the link STALE | At most until 500 ms after HOLD was sent | Each zero puts the controller's own brake off | `the_zeros_after_a_stop_do_not_depend_on_commands`, `stale_link_zeros_and_hold_until_down` |
| `time_boot_ms` was 0 | The time of the command, in the controller's clock (see "the date, and who has the chair" below) | The controller can judge the age ("The date in a setpoint") | `a_setpoint_carries_the_controllers_time_of_its_command` |
| After a refused GUIDED the next engage went out at once | Refused for 2.1 s (`TOO_SOON`); `RELEASE_NEEDED` if the controller has said that its brake is set | The controller starts its 2 s again at each try | `after_a_refused_mode_the_next_try_waits_two_seconds`, `the_operator_is_told_to_use_the_release_switch` |

Pinned cases that changed, all because of rule 9:

| Case | Before | Now |
|---|---|---|
| `pinned_estop_forces_disarm_and_hold_out_of_the_passengers_manual` | every 500 ms: 8 of each in 4 s | after 0, 0.5, 1, 2 and 3 s: 5 of each |
| `pinned_stick_yield_requests_hold_and_can_undo_a_switch_to_manual` | HOLD three times, then given up | 5 times in 4 s, and on |
| `pinned_stale_link_hold_is_repeated_for_ten_seconds` (was `..._each_second_until_down`) | 4 HOLD, none when DOWN | after 0, 0.5 and 1 s, then each second until 10 s after the last heartbeat, also when DOWN |

Also `unanswered_command_is_retried_then_reported` (a fourth HOLD) and `estop_called_every_tick_is_one_until_it_is_confirmed` (was `estop_called_every_tick_is_one_estop`: one after the confirmation is a new e-stop).

### 2026-12-29: inputs, answers and what is shown

Needs chariot-contracts with `MavState.samples` and `AckermannCmd.ts_ms`. The terminator's cases are in `mavcore/input_test.cc`, the node's in `src/impl/node_test.cc`.

| Before | Now | Reason | Tests |
|---|---|---|---|
| The EKF's position and the autopilot's failsafe were checked for an engage, not while driving | Losing one ends driving with HOLD (`CONDITION_LOST`), on receipt. A failsafe also refuses an engage | The conditions of an engage hold for the whole drive | `an_ekf_without_a_position_ends_driving_on_receipt`, `a_failsafe_status_ends_driving_and_refuses_an_engage` |
| A stick channel without a value counted as neutral, and so did a receiver that had gone | Unknown: no arm, no engage, and driving ends (`DATA_STALE`) | Unknown is not neutral | `a_stick_channel_without_a_value_is_unknown_not_neutral`, `a_receiver_that_goes_away_is_missed_and_none_at_all_is_not` |
| An old RC or EKF report ended driving only if other frames had come within 500 ms | Always | A report's age does not depend on others | `reports_expire_although_the_link_is_quiet` |
| Any ACK with the command's number was the answer; IN_PROGRESS too | Only one addressed to us or to nobody; IN_PROGRESS extends the wait, up to 3 s. Stream requests go one at a time | An ACK names only the command | `a_hold_is_done_when_a_heartbeat_shows_it`, `a_hold_is_not_repeated_over_someone_elses_mode`, `a_disarm_is_done_when_a_heartbeat_shows_it`, `in_progress_extends_the_wait_and_not_for_ever`, `stream_requests_are_asked_one_at_a_time`, `a_refusal_that_was_not_for_this_guided_still_ends_in_hold`, `answers_to_others_are_not_ours` |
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

Cases that changed: `pinned_stale_data_is_refusal_eleven` also fixes 12 to 14 and the new events. `commands_are_clamped` is now `commands_are_clamped_and_keep_their_curvature`; `old_and_repeated_sequence_numbers_are_dropped` is now `old_and_repeated_commands_are_dropped`; `sequence_numbers_restart_wrap_and_two_feeds` is now `a_restarted_or_wrapped_publisher_drives_on`, because the date orders the commands and the feeds no longer alternate.

### 2026-12-29: the byte channel

Rule 14. The cases are in `mavcore/transport_test.cc`, `mavproto/frame_test.cc`, `mavcore/input_test.cc` and `src/impl/node_test.cc`.

| Before | Now | Reason | Tests |
|---|---|---|---|
| A terminal that had hung up stayed open and was read in a busy loop | Closed after its last bytes. One that is readable without data is read every 5 ms | The link looked quiet instead of gone | `a_terminal_that_hung_up_is_closed_after_its_last_bytes`, `the_last_bytes_before_a_hangup_are_read`, `a_terminal_that_is_readable_without_data_is_no_busy_loop` |
| A closed device was reopened at once, again and again if it failed | At most once a second | The same | `a_device_that_fails_again_and_again_is_opened_once_a_second` |
| Errors of the serial settings were ignored | With a baud rate the port must take them | A wrong speed looks like a silent autopilot | `a_serial_port_with_a_baud_rate_must_take_its_settings` |
| The writer closed the descriptor under the reader; the first UDP peer was stored without the lock | Only the reader's thread closes; the peer is stored under the lock | The number could have been another file's | `a_writer_that_finds_the_device_gone_leaves_the_descriptor_to_the_reader`, `reader_and_writer_share_a_dying_device`, `the_first_udp_peer_and_a_writer_at_once` |
| A TCP connect held up the end of the process for up to 2 s | It is cancelled. A host *name* is still looked up without a limit: use an address | The end must not wait | `a_connect_that_waits_can_be_cancelled` |
| The beginning of a frame waited for its rest without limit and held back what followed | Given up after 400 ms; the frames behind it are dated when they were read | A takeover behind it was seen late | `the_beginning_of_a_frame_does_not_hold_back_the_rest`, `a_frame_that_never_ends_can_be_given_up` |
| A MAVLink 2 frame with an empty payload was taken | It is none | MAVLink never cuts the first byte | `an_empty_payload_is_no_mavlink_2_frame` |
| `seq_gaps` followed the first sender heard; a repeated number counted as 255 lost | The autopilot's sequence; repeats, late numbers and restarts are counted apart | The number was no measure of the link | `sequence_gaps_counted`, `the_sequence_is_the_expected_sources` |
| The same sample again made position and attitude fresh | It does not | An arrival is no new measurement | `the_same_sample_again_does_not_get_younger` |

### 2026-12-29: every write is decided

Rules 1, 8, 9 and 12. The cases are in `mavcore/stop_test.cc` and `mavcore/transport_test.cc`. No older case changed.

| Before | Now | Reason | Tests |
|---|---|---|---|
| The rest of a half-sent frame left without a look at what had been received | It is judged like a new frame. A stop, and what is in its way, does not wait for input | A valid setpoint or arm left after a takeover | `the_rest_of_a_frame_waits_for_what_is_unread`, `input_without_end_does_not_hold_a_stop_back` |
| An interrupted write was repeated at once | It returns, and is decided anew. A datagram too; a full UDP socket is no refusal any more | The interruption may have taken long | `an_interrupted_write_is_decided_anew`, `an_interrupted_write_is_not_tried_again_by_itself`, `no_time_passes_unnoticed_before_a_write` |
| The rest of a HOLD left after the 10 s without a heartbeat, the rest of a zero at any age | Both end with a wrong checksum | A late HOLD takes MANUAL from the passenger | `the_rest_of_a_stop_is_not_sent_into_silence_either`, `the_rest_of_a_zero_is_judged_too` |
| A call from an event callback was not checked for a gap, and one that came late could hide it | Every entry checks first; a command also by the clock of now | The command after the gap is no reason to drive on | `a_call_from_a_callback_does_not_renew_what_has_passed`, `a_command_that_waited_does_not_renew_what_has_passed` |
| That a stop had left once counted on the next connection too | It must leave on the present one | The new connection had not carried it | `what_left_on_the_old_connection_proves_nothing_on_the_new_one` |
| A MANUAL read before the stop was asked for answered it. ACKs and reports from before a request had left counted for it | Only what was read after it | Old reports wait in the queue | `a_manual_from_before_the_request_does_not_answer_it`, `sticks_and_then_manual_in_one_report_leave_the_person_the_chair`, `an_ack_from_before_a_hold_left_is_not_its_answer`, `an_answer_from_before_the_request_is_none` |
| A mode that waited for the channel could follow a HOLD that was asked for later | It is withdrawn (`STOPPING`) | Nothing opposite follows a stop | `a_mode_that_waits_does_not_follow_a_stop` |

### 2026-12-29: the date, and who has the chair

Rule 9 and "The date in a setpoint". The cases are in `mavcore/stop_test.cc`.

| Before | Now | Reason | Tests |
|---|---|---|---|
| `time_boot_ms` was this computer's clock, for the receiver to compare by a reference of its own | The controller's clock, echoed from `ATTITUDE`. Without one younger than 1 s the drive ends with HOLD (`DATA_STALE`) and no engage begins; the zeros after a stop then have 0 | The receiver refuses any other date. Nothing has to be estimated, and a delay from the start is no longer hidden | `a_setpoint_carries_the_controllers_time_of_its_command`, `a_date_is_never_younger_than_its_command`, `whatever_the_delays_no_date_is_younger_than_its_command`, `without_a_report_of_the_last_second_the_drive_ends`, `a_controller_that_started_again_has_another_clock` |
| A GUIDED request that had left was forgotten if the engage ended with a HOLD, by an e-stop or by a new engage, or if any ACK of a mode had come | HOLD follows if it takes effect within 3 s, however the engage ended, also on a new connection | A person's MANUAL answers the HOLD, and may be older than our GUIDED | `a_guided_that_takes_effect_after_a_takeover_is_undone` |
| A forced disarm was sent for 10 s after it first left on each connection, whoever had the chair by then | 10 s from the request, over all connections. After that and on a new connection the heartbeat decides, and MANUAL holds it back | It must not reach a chair that a person drives | `a_forced_disarm_is_sent_into_silence_for_10_s_from_the_request`, `one_that_never_left_waits_for_a_heartbeat_after_10_s`, `on_a_new_connection_a_forced_disarm_waits_for_the_first_heartbeat`, `a_link_that_breaks_every_second_does_not_repeat_a_forced_disarm` |
| An e-stop asked for again while one stood unconfirmed was ignored without end | After 10 s it is a new one | Otherwise nothing could stop a person's chair any more | `a_new_estop_after_10_s_is_a_new_request` |

Cases that changed: `a_setpoint_carries_the_time_of_its_command` became the first one above; it pinned this computer's clock. `an_estop_that_never_left_is_not_given_up` is `an_estop_that_never_left_still_stands`: nothing is sent after 10 s until a heartbeat. In `a_stop_does_not_need_to_hear_the_autopilot`, `a_person_in_manual_answers_a_hold_but_no_forced_disarm`, `only_the_connection_that_is_there_confirms_a_stop`, `the_rest_of_a_stop_is_not_sent_into_silence_either` and `what_left_on_the_old_connection_proves_nothing_on_the_new_one` the number or the place of the forced disarm follows the new rule. In `pinned_stale_link_hold_is_repeated_for_ten_seconds` and `stale_link_zeros_and_hold_until_down` a silent autopilot ends the drive after 1 s instead of 1.5 s, so there is one HOLD more in the same 7 s; `reports_expire_although_the_link_is_quiet` gets an `ATTITUDE`.
