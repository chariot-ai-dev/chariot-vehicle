# test

`check.hh` is the unit tests' harness. The unit tests stand beside their code (`mavproto/`, `mavcore/`, `src/impl/`, `cli/`) and run with
`bazel test @chariot_vehicle//...` in the chariot master. Board and HIL fixtures live in chariot-firmware.

The suites below need ArduRover's simulator (SITL) and are not `bazel test` targets. `ARDUPILOT` is a checkout of the
ArduPilot commit in the master's source lock with `build/sitl/bin/ardurover`. Run one suite at a time per `INSTANCE`
(TCP ports 5760 + 10 x instance).

Build, in a chariot master checkout:

```sh
bazel build @chariot_vehicle//test/sitl:sitl_test @chariot_vehicle//cli:mavcli_bench
SITL_TEST=$(realpath "$(bazel cquery --output=files @chariot_vehicle//test/sitl:sitl_test)")
MAVCLI=$(realpath "$(bazel cquery --output=files @chariot_vehicle//cli:mavcli_bench)")
```

Then, in this repository, with `ARDUPILOT`, `RUN` (a directory for the run) and `INSTANCE` exported:

| # | Suite | Command | Steps |
|---|---|---|---|
| 1 | the connector library | `SITL_TEST=$SITL_TEST test/sitl/run_sitl.sh --keep` | 40 |
| 2 | the same, the chair's sensor set (no compass) | `SITL_TEST=$SITL_TEST test/sitl/run_sitl.sh --nocompass --keep` | 11 |
| 3 | mavcli, every subcommand | `MAVCLI=$MAVCLI SITL_TEST=$PWD/test/cli/mavcli_sitl.py test/sitl/run_sitl.sh --keep` | 23 |
| 4 | mavcli session | `MAVCLI=$MAVCLI SITL_TEST=$PWD/test/cli/session_sitl.py test/sitl/run_sitl.sh --keep` | 18 |
| 5 | the nodes under the Theia supervisor | `test/node/run_node_sitl.sh --build --keep`, with the variables its header lists | 25 |

Every step must pass and none may be skipped. Suites 3 and 4 stream RC overrides, so they need the bench build and
a plain ArduRover: the chair's controller takes no motion from overrides. Suite 5 needs
the composition `system/mavlink_tester` of the chariot master and Theia's environment in a container. It runs another
simulated vehicle with `SITL_ARGS`, `SITL_PARM` and `PHYS_CMD`.
