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

Open, carried over unchanged: see README, "Behaviours to know" and "Gaps carried over".
