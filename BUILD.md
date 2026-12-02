# Building Abyssal

The firmware builds with Waf. Never run `waf` with `sudo`.

## Prerequisites

Linux with Python 3, a C++ compiler, and the usual build tools.
On Debian/Ubuntu, the required packages are listed in
`Tools/environment_install/install-prereqs-ubuntu.sh`.

## Configure and build (SITL)

```sh
./waf configure --board sitl
./waf sub
```

This produces `build/sitl/bin/ardusub`.

Other useful targets:

```sh
./waf configure --board sitl     # configure for software-in-the-loop
./waf sub                        # build the Abyssal binary
./waf --targets tests/test_math  # build a specific unit test
./waf list_boards                # list available boards
./waf clean                      # clean the current board build
./waf distclean                  # clean everything
```

## Running SITL

```sh
Tools/autotest/sim_vehicle.py -v ArduSub
```

This starts the simulated vehicle. Connect a ground station
(QGroundControl) to UDP port 14550, or run the dashboard:

```sh
python3 dashboard/server.py --mavlink udp:127.0.0.1:14550
```

## Running the SITL integration tests

```sh
Tools/autotest/autotest.py build.Sub test.Sub
```

The Sub test suite is in `Tools/autotest/ardusub.py`.

## Running the new modes' unit tests (no hardware needed)

The pure logic of the two new modes is tested with standalone
host-compiled harnesses:

```sh
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/inspect_logic_test.cpp -o /tmp/inspect_logic_test && /tmp/inspect_logic_test
g++ -std=c++17 -Wall -Wextra -I ArduSub ArduSub/tests/track_logic_test.cpp -o /tmp/track_logic_test && /tmp/track_logic_test
```

## Build notes

- `waf` must be called from the repository root.
- The first SITL build downloads the toolchain pieces it needs and
  takes a while; later builds are incremental.
- The two new flight modes (INSPECT 22, TRACK 23) are part of the
  normal `sub` target — no extra build flags are needed.
