# turtlebot2i-runtime

A standalone C++20 runtime for the TurtleBot 2i, with no ROS. One process
reads the robot's sensors straight from USB, makes control decisions on
pinned real-time threads, and writes motor commands back. Threads pass
data through fixed, lock-free buffers, so the control path does no heap
allocation and takes no locks.

**Status: phase 1.** The Kobuki base drives under keyboard teleop at 50 Hz.
Bumper, cliff, wheel-drop and over-current stops take effect within the same
tick, and the program reports its own latency. The arm, cameras and neural
inference come in later phases (see [docs/architecture.md](docs/architecture.md)).

## How the code is laid out

Each folder under `src/` is one layer. A layer only uses the layers above it
in this list, so you can read the code top to bottom.

```
src/
├── core/                  Building blocks with no robot knowledge
│   ├── clock.hpp            one monotonic clock, in nanoseconds
│   ├── spsc_ring.hpp        lock-free queue: one producer, one consumer
│   ├── mailbox.hpp          lock-free "latest value wins" slot (triple buffer)
│   ├── seqlock.hpp          lock-free snapshot: one writer, many readers
│   ├── latency_histogram.hpp  allocation-free timing statistics
│   └── realtime.*           pin a thread to a core, SCHED_FIFO, lock memory
│
├── drivers/kobuki/        Talking to the Kobuki base over serial
│   ├── protocol.hpp         packet layout, ids, bit masks, plain structs
│   ├── frame_parser.*       raw bytes -> checksum-valid packets -> Feedback
│   ├── packet_builder.*     commands -> bytes; (v, w) -> speed + radius
│   └── serial_port.*        termios raw mode, 115200 baud, FTDI low latency
│
├── control/               Deciding what the base should do
│   ├── messages.hpp         MotionCommand and BaseState, shared between threads
│   ├── safety_supervisor.*  latches bumper/cliff/wheel-drop/over-current faults
│   └── base_controller.*    one control tick: safety, limits, ramps, output
│
├── telemetry/             Letting other processes watch the robot
│   ├── shm_topic.hpp        newest value in shared memory: one writer, many readers
│   ├── base_publisher.hpp   drive program -> /tb_base   (pose, speeds, faults)
│   ├── camera_publisher.hpp Astra watcher -> /tb_depth, /tb_colour
│   └── jpeg_encoder.*, web_server.*   what the viewer bridge needs
│
├── mapping/               Building the global map
│   ├── depth_scan.*         depth image -> nearest obstacle per direction
│   └── occupancy_grid.*     scans + pose -> free / occupied / unknown cells
│
└── app/                   Wiring it together into a program
    ├── shared_state.hpp     the ONLY data threads share
    ├── control_loop.*       the real-time thread: packet in -> command out
    ├── keyboard_teleop.*    drive from the terminal
    └── main.cpp             start-up order, shutdown, latency report

tools/viewer_bridge.cpp    serves the live viewer (docs/viewer.md)
tools/telemetry_sim.cpp    a pretend robot and camera for trying the viewer
viewer/                    the viewer's web page (runs in a browser on the laptop)
tools/fake_kobuki.cpp      a simulated Kobuki on a pseudo terminal
tests/                     unit tests (no external test library needed)
docs/architecture.md       threads, buffers, safety rules, roadmap
```

Two rules keep this readable:

- `control/` does no I/O and reads no clock. Time and sensor data are passed
  in, so every control decision can be unit-tested and replayed exactly.
- Threads share nothing except what is in `app/shared_state.hpp`.

## How data flows (phase 1)

```
Kobuki ──serial──▶ control thread ──serial──▶ Kobuki
 (50 Hz feedback)   parse → safety → limits → speed/radius
                        ▲                 │
       MotionCommand    │                 │ BaseState
       (Mailbox)        │                 ▼ (SeqLock)
                    keyboard teleop (main thread, prints status)
```

The Kobuki's own 50 Hz feedback drives the control thread. Each packet that
arrives triggers exactly one tick and one command, so there is no second timer
that can drift against the base.

## Build

Needs a C++20 compiler (GCC 13+ or Clang 17+) and CMake 3.20+. Nothing else.

```bash
cmake -S . -B build                      # add -DTB_TARGET_NUC=ON on the robot
cmake --build build -j
./build/unit_tests                       # or: ctest --test-dir build
```

Options: `-DTB_TARGET_NUC=ON` tunes code for the NUC's Celeron J3455, and
`-DTB_SANITIZE=ON` builds with AddressSanitizer and UndefinedBehaviorSanitizer.

## Run without the robot

```bash
./build/fake_kobuki --bump-at 5          # prints e.g. "fake Kobuki on /dev/pts/3"
./build/turtlebot_runtime --port /dev/pts/3 --no-realtime
```

Drive with `w`/`s` (speed), `a`/`d` (turn) and `space` (stop). Five seconds
in, the fake bumper fires, and the status line shows `faults: BUMPER` with
output velocity 0. Press `c` to clear, and `q` to quit and print the latency
report.

## See what the robot sees: the live viewer

```bash
./build/telemetry_sim &                  # or the real drive program and watcher
./build/viewer_bridge --www viewer
```

Then open `http://<robot>:8080` in a browser on the laptop (or
`http://localhost:8080` on the same machine). It shows the camera picture,
the map built so far, the driven path, the depth points in 3D and a model of
the robot. The page only receives data; it cannot drive the robot. See
[docs/viewer.md](docs/viewer.md).

## Listen to the robot without driving it

```bash
./build/kobuki_monitor --port /dev/ttyUSB0 --seconds 10
```

`kobuki_monitor` opens the serial port read-only, so it cannot send the base
anything. It prints one line of decoded sensors per second, then a summary:
packet rate, checksum errors, which sub-payloads arrived and the packet
period. Add `--record FILE` to save the raw bytes. The user needs to be in
the `dialout` group to open the port.

On the real base (2026-12-23, on the adapter, standing still) it reports:

```
10.01 s, 32644 bytes, 502 packets ok (50.1 Hz), 0 checksum errors
packets without sensor block: 0, wrong-size blocks: 0, base clock steps other than 20 ms: 0
blocks seen (id:count): 1:502 3:502 4:502 5:502 6:502 16:502
packet period (host clock)   n=501      p50<= 19.990 ms  p99<= 20.280 ms  max= 20.420 ms
```

The first 324 bytes of such a capture are checked in as
`tests/kobuki_capture.hpp`, and the unit tests decode them.

## First motion: the wheel test

Prop the robot up so both wheels are off the floor, then:

```bash
./build/kobuki_wheel_test --port /dev/ttyUSB0 --wheels-off-floor
```

It listens for 0.5 s, turns both wheels forward at 0.05 m/s for 2 s with
0.5 s ramps, sends zero velocity, and prints how far each wheel turned
(about 0.075 m each). `--spin` turns the wheels in opposite directions,
`--reverse` flips the direction, and `--speed` / `--seconds` change the run
within hard limits of 0.10 m/s and 5 s.

It stops on Ctrl-C, a closed terminal or SSH session, a bumper press (tap
the bumper to stop it by hand), motor over-current, 100 ms without a packet,
and the time limit. A guard process sends the stop if the program itself is
killed. All of this has been exercised against `fake_kobuki`.

For a drive on the floor, replace `--wheels-off-floor` with `--on-floor`. The
base's sensors must agree with the flag: wheels-up needs both wheel-drop
sensors triggered, while on-floor needs no wheel-drop, no cliff and the
charger unplugged, and stops the moment the robot is lifted or reaches an edge.

## Driving at the speed that was asked for

The real base runs slower than commanded: asked for 100 mm/s it does 55-75,
asked for 50 it does about 22. Its gyro also has an offset it does not
remove, so its own heading drifts 0.1-0.3 deg/s while standing still.
`src/control/` corrects both:

- `odometry.hpp`: wheel speeds from the encoders, and a heading integrated
  from the raw gyro with the offset measured whenever the robot is at rest.
- `speed_corrector.hpp`: one per wheel. Adds to the command until the
  measured speed matches the target. The extra is bounded, the result never
  exceeds the caller's cap, and a wheel that will not turn (jammed, or its
  encoder stopped counting) or that runs away is reported instead of pushed.
- `drive_corrector.hpp`: the two together. `BaseController` uses it on every
  tick (`BaseLimits::speed_correction`), and so does the wheel test:

```bash
./build/kobuki_wheel_test --port /dev/ttyUSB0 --wheels-off-floor --closed-loop
```

With `--closed-loop`, `--speed` is the speed the wheels should really reach.
The 0.10 m/s cap still applies to what goes on the wire, so on this robot
targets up to about 0.05 m/s can be met.

So far this is proven only against the simulated base
(`src/sim/base_model.hpp`), which copies the real robot's shortfall and gyro
offset. `fake_kobuki` uses the same model; `--ideal` gives the old perfect
robot, and `--jam-at`, `--freeze-encoders-at`, `--no-gyro` and `--shortfall`
exercise the failure paths. In simulation a 0.05 m/s, 4 s run covers 0.083 m
uncorrected and 0.168 m corrected, against a target of 0.175 m.

## Run on the robot

```bash
sudo ./build/turtlebot_runtime --port /dev/ttyUSB0
```

Root (or `CAP_SYS_NICE` and `CAP_IPC_LOCK`) is needed to lock memory and to
run the control thread under `SCHED_FIFO` on core 1. Without them the program
still runs, but warns that it is not real-time.

On exit it prints something like:

```
packet period                n=174      p50<= 20.000 ms  p99<= 21.120 ms  max= 22.244 ms
packet -> command latency    n=175      p50<=  0.020 ms  p99<=  0.030 ms  max=  0.056 ms
```

(Those numbers come from the fake Kobuki on a desktop. The robot's own
numbers are the phase 1 deliverable.)

## Safety behaviour

| Event | Response | Resumes when |
| --- | --- | --- |
| Bumper, cliff, wheel drop, motor over-current | Velocity 0 on the same tick, fault latched | Cause gone **and** operator presses `c` |
| A wheel not turning for 0.6 s while asked to, or running well above what was asked for 0.5 s | Velocity 0, fault latched | Operator presses `c` |
| 3 control ticks in a row over 5 ms | Velocity 0, fault latched | Loop back on time **and** operator presses `c` |
| Operator command older than 100 ms | Ramp down to 0 | A fresh command arrives |
| No packet from the base for 60 ms | Link marked lost, zero commands sent | Packets resume |
| Program exits | A final zero-velocity command is sent | n/a |

Keep a hand near the robot's power switch anyway.
