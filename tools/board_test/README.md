# board_test

Drives the simulated chair inside the controller's firmware (build variant `hil`) through the chair's own processes, on the board, and
takes those processes away while it drives. `board_test` without arguments says what it does, what it needs and what its exit status means.

```sh
# for the board: one static file, copied there and deleted again
aarch64-linux-gnu-g++ -std=c++17 -O2 -static -pthread -o board_test tools/board_test/board_test.cc
board_test dry                # as the user of the processes
board_test path
sudo board_test kills         # sudo for the RPMsg channel sim-state alone; it then becomes the user of the processes
board_test stop --release
```

It refuses unless the controller offers the channel `sim-state`: only the simulated chair does.

`check_fields.py` compares the protobuf field numbers in the source with the `.proto` files of chariot-contracts, chariot-motion and Theia.
Run it after a change there.
