# system

`vehicle/package.art`: the nodes MavLink (owns the file descriptor) and MavCtrl. It imports `system.contracts` and
`system.mavlink` from chariot-contracts; `tools/gen_code.sh` links them in for the time of a code generation.
