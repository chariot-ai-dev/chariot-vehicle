# system

`vehicle/package.art`: the nodes MavLink (owns the file descriptor) and MavCtrl, and ChairSignals (lamps and sounds), which
belongs into a process of its own. It imports `system.contracts`, `system.mavlink` and `system.signals` from chariot-contracts; `tools/gen_code.sh` links them in for the time of a code generation.
