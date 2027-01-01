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
│   ├── odometry.*           wheel speeds from the encoders, heading from the gyro
│   ├── speed_corrector.*    makes one wheel reach the speed asked for
│   ├── drive_corrector.*    the two above for both wheels
│   ├── motion_executor.*    "forward 20 cm", "turn 10 degrees": heading hold,
│   │                        closed-loop turns, knows when a move has ended
│   ├── manual_drive.*       steering by hand: requests that run out by
│   │                        themselves, forward only, limited and ramped
│   ├── path_follower.*      follows lines and arcs with LQR or MPC: sideways
│   │                        and heading error in, turn rate out
│   ├── path_lqr.hpp         the LQR gain and its cost-to-go
│   ├── path_mpc.*           MPC: a plan over the next 6 s with the limits in
│   │                        it, and the solver for it
│   ├── path_policy.*        a small neural network that steers in LQR's or
│   │                        MPC's place, trained to answer like them or
│   │                        trained through a model of the robot (DPC)
│   ├── clearance_message.hpp  what an obstacle watcher tells the drive program
│   └── base_controller.*    one control tick: safety, limits, ramps, output
│
├── perception/            What the cameras say about the room
│   └── depth_clearance.hpp  depth image -> floor, nearest thing ahead, room
│                            on each side (no camera SDK; drawn-scene tests)
│
├── telemetry/             Letting other processes watch the robot
│   ├── shm_topic.hpp        newest value in shared memory: one writer, many readers
│   ├── shm_history.hpp      the last N values, for readers that must see every one
│   ├── base_publisher.hpp   drive program -> /tb_base, /tb_base_log (pose, speeds, faults)
│   ├── camera_publisher.hpp Astra watcher -> /tb_depth, /tb_colour
│   └── jpeg_encoder.*, web_server.*   what the viewer bridge needs
│
├── mapping/               Building the global map
│   ├── depth_scan.*         depth image -> nearest obstacle per direction
│   └── occupancy_grid.*     scans + pose -> free / occupied / unknown cells
│
├── recording/             Saving drives for training
│   └── recording_writer.*   pictures, depth, wheel data and commands -> files
│
├── teleop/                Driving from the laptop's keyboard
│   └── teleop_protocol.hpp  page messages, keys to speeds, late-message filter
│
├── sim/base_model.hpp     a pretend Kobuki with the real one's faults
│
└── app/                   Wiring it together into a program
    ├── shared_state.hpp     the ONLY data threads share
    ├── control_loop.*       the real-time thread: packet in -> command out
    ├── keyboard_teleop.*    drive from the terminal
    └── main.cpp             start-up order, shutdown, latency report

tools/viewer_bridge.cpp    serves the live viewer (docs/viewer.md)
tools/telemetry_sim.cpp    a pretend robot and camera for trying the viewer
tools/drive_recorder.cpp   records drives for training (docs/recording.md)
tools/teleop_server.cpp    keyboard driving: passes the page's requests to
                           kobuki_drive (docs/teleop.md)
teleop/                    the keyboard driving page (runs in a browser on the laptop)
python/tb_recording.py     reads a recording in Python (Kaggle, Colab)
python/check_recording.py  checks a recording with plain Python (runs on the NUC)
python/twin/               fits models of the robot to the drive logs: a delay plus a lag,
                           and a small recurrent network (docs/twin.md)
extras/ident/              drives that vary speed and turn rate, as data for those models
viewer/                    the viewer's web page (runs in a browser on the laptop)
tools/fake_kobuki.cpp      a simulated Kobuki on a pseudo terminal
tools/kobuki_drive.cpp     the long-running drive program (moves on request)
tools/kobuki_drive_cmd.cpp sends it one request and prints the answer
tools/path_policy_data.cpp asks LQR or MPC for their answers, to train a network on
python/train_path_policy.py  trains that network (PyTorch); models/ holds the result
python/dpc/                trains a network by driving the models of the robot instead
                           of copying a controller (DPC, docs/dpc.md)
tools/watcher_replay.cpp   runs the obstacle watcher's decision over recorded depth
tools/kobuki_wheel_test.cpp  one timed wheel run, for first tests and measuring
tools/kobuki_monitor.cpp   listen-only check of the base
extras/astra_drive/        Astra obstacle watcher and drive script (needs
                           Orbbec's SDK; not built by CMake)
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

## Drive it from the keyboard

```bash
./build/teleop_server --www teleop       # beside kobuki_drive; prints the address to open
```

Hold `W`, `A` or `D` in the page to steer; let go and the robot stops. It is
for recording a person's steering as training data. The drive program keeps
every stop it has, stops by itself 300 ms after the page falls silent, and
the page needs a key that the server prints. Who can drive, what stops the
robot and what gets recorded are in [docs/teleop.md](docs/teleop.md).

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

## Driving in moves: `kobuki_drive`

`kobuki_wheel_test` does one timed run and exits. Driving a path that way
meant one program run per step, and the first floor drive (9 steps, 5 turns,
1.8 m) showed what that costs: the base chirped at every connect and
disconnect, each step waited 1.5 s for the gyro, each straight crept
0.4-1.2 degrees left, a 10 degree turn gave about 9, and turns under about
8 degrees did nothing at all.

`kobuki_drive` opens the base once and stays connected. Moves are asked for
with `kobuki_drive_cmd`:

```bash
./build/kobuki_drive --port /dev/ttyUSB0 --on-floor --clear-port 47800 \
    --stop-file /tmp/tb_stop --armed-file /tmp/tb_armed &
./build/kobuki_drive_cmd fwd 0.20      # forward 20 cm
./build/kobuki_drive_cmd turn -10      # 10 degrees right
./build/kobuki_drive_cmd status
./build/kobuki_drive_cmd quit
```

What is different (`src/control/motion_executor.hpp`):

- **One heading for the whole session.** A turn adds its angle to a heading
  setpoint; a straight steers to hold the setpoint, using the gyro. What one
  move leaves over, the next takes out, so errors do not add up.
- **Turns are closed on the angle**, not on a timer, and never plan slower
  than a speed the wheels can hold, so a 2 degree turn turns. The gyro sees
  what the encoders cannot (tyre scrub, unequal wheels).
- **It stops early by as much as the wheels coast**, and learns how much
  from each move.
- **Steps can run together.** `fwd` sent while a forward move is running
  moves the finish line instead of queueing, so a string of steps is one
  continuous drive. There is never more than 0.30 m committed ahead.
- With no raw gyro in the stream, or with the wheels off the floor, it uses
  the encoders and says so (`by=encoders`).

Every stop of the wheel test is kept (see the top of
`tools/kobuki_drive.cpp`), including the guard process that stops the wheels
if the program is killed. A stop during a move now also latches until
`kobuki_drive_cmd clear`. Forward moves obey the obstacle watcher, and stop
if it reports something nearer than `--side-min` (0.30 m) to the centreline
on either side.

In simulation (`extras/astra_drive/drive_sim.sh`, robot model set up with the
floor's faults: 46 mm/s shortfall, right wheel 2% long, 10% turn scrub) the
floor drive's path of 9 steps and 5 turns ends within 2 cm and 0.4 degrees of
where it was asked to. The old tool on the same simulated robot ends 28 cm
and 15 degrees off (on the real floor it was about 6 degrees). Turns of 2 to
90 degrees end within a degree, and four 20 cm steps sent in a row run as one
0.8 m drive that never drops below 49 mm/s.

On the real robot (first session, 2026-12-24, 2.4 m on the floor with no stop
triggered): 60 cm rolls measured 0.597 to 0.600 m and held heading within
0.21 degrees by the gyro while the encoders alone drifted up to 3.2; 30
degree turns gave 29.8 and 29.5; 5 degree turns gave 4.4 and 4.6. What that
session found wrong was in the obstacle watcher and the drive script, see
`extras/astra_drive/README.md`.

## Following a path with LQR

A move holds a heading, but never asks where the robot is sideways. Pushed
5 cm to one side, it carries on along a parallel line. `line` and `arc`
close that loop (`src/control/path_follower.hpp`, which also has the model
and the maths):

```bash
./build/kobuki_drive_cmd --timeout 120 line 1.2 0.10   # a line 1.2 m long, 10 cm to the left
./build/kobuki_drive_cmd --no-wait line 0.3            # pieces sent while one runs are added on:
./build/kobuki_drive_cmd --no-wait arc 1.0 45          #   a 45 degree arc of 1 m radius to the left
./build/kobuki_drive_cmd --timeout 120 line 0.3
```

- **The model.** A robot with two driven wheels cannot move sideways, so at
  rest LQR has nothing to work with. Moving along the path at speed `v` it
  has: sideways error changes at `v` times the heading error, and the heading
  error changes at the turn rate. That is linear in the two errors, and LQR
  gives the two gains of `turn rate = -k_y * sideways - k_th * heading`.
- **The weights** are set by what counts as a large error (5 cm, 20 degrees;
  `--lqr-y-tol`, `--lqr-heading-tol`) and by the turn rate there is.
- **The limits.** Each wheel stays between the creep speed and `--speed`, so
  the robot drives at 0.0375 m/s and can turn at up to 6.2 deg/s on top.
  The sideways error that goes into the law is clipped, so that far from the
  path the robot approaches it at 40 degrees at most.
- **Every stop of the drive program applies.** A path needs the obstacle
  watcher's "clear" throughout. On "not clear" the robot stops at once, as
  always, but keeps the path for 10 s and follows it again from where it
  stands once the watcher says "clear". More than 0.40 m or 80 degrees off
  the path, it stops and locks.
- **It corrects only what it measures.** Position comes from the wheels and
  the gyro, so it drifts, and nothing here looks at the room.

In simulation (`extras/astra_drive/path_sim.sh`, the same floor robot as
above) a line laid 10 cm to the left is reached within 1 cm after 43 cm of
travel, passed by 2 mm, and the robot ends 1.210 m ahead and 0.104 m to the
left by the simulator's truth, heading 0.1 degrees. The line, arc, line path
above ends within 1 cm and 0.4 degrees of where it should.

`kobuki_drive_cmd lqr 0.02 20` (or `drive.sh lqr 20 20`, in millimetres)
changes the two tolerances for the paths that follow, without a restart;
alone, `lqr` prints them and the gains they give.

On the real robot (2026-12-27, lab floor, every figure by the robot's own
wheels and gyro; no tape measurement was taken):

| Run | Result |
| --- | --- |
| Wheels up, `line 1.0 0.05` | 5 cm sideways error to 0.0 mm, heading swing 9.0 degrees, no faults |
| `line 1.0` | within 1 mm of the line throughout, heading within 0.3 degrees; the encoders alone would have been 0.6 degrees off |
| `line 2.0 -0.10` | swing 17.7 degrees, within 1 cm after 46 cm (12.6 s), past the line by 1.0 mm, ended 0.8 mm and 0.04 degrees off |
| `line 0.3`, `arc 1.0 -45`, `line 0.3` | turned 44.7 degrees, ended 1.217 m ahead and 0.503 m right (planned 1.22 and 0.51), sideways error under 1 mm |

The simulation, run before each drive, had said 16.6 degrees and 46 cm
(12.6 s) for the 2 m line. The same line with three settings of the weights:

| `lqr` | Swing | Within 1 cm after | Turn rate at its limit | Simulation said |
| --- | --- | --- | --- | --- |
| 0.10 20 (gentle) | 11.4 degrees | 84 cm (22.4 s) | 0.3 s | 10.6 degrees, 82 cm |
| 0.05 20 (as started) | 17.7 degrees | 46 cm (12.6 s) | 1.9 s | 16.6 degrees, 46 cm |
| 0.02 20 (keen) | 26.6 degrees | 30 cm (8.5 s) | 3.9 s | 24.7 degrees, 31 cm |

![Sideways error and heading for the three settings, robot against simulation](docs/lqr_weights_real_vs_sim.png)

What those drives showed that is not LQR's doing:

- **The side check follows the robot's nose, not the path.** The watcher
  reports the room on each side of where the camera points. Steering onto a
  line swings the robot by 11 to 27 degrees, and then something beside the
  path is "on the centreline": a cabinet 25 cm off stopped a line 10 cm to
  the left after 34 cm, and a couch 27.5 cm off stopped the keen setting
  after 13 cm. Both stops were correct by the rule as it is. A path with a
  swing needs that much more room on the side it swings to, or weights that
  swing less. The check itself is unchanged.
- **Dark carpet.** Two runs paused for an instant when the watcher lost the
  floor and carried on by themselves; one start was refused for the same
  reason and worked at the second try.
- **Wheels and gyro disagree.** On the 2 m line the encoders say the robot
  ended about 2 degrees from where the gyro says. The follower goes by the gyro.
  Which one is right decides where the robot really ended, by up to a few
  centimetres, and only a measurement on the floor can tell.

`extras/astra_drive/path_log.py` reads the drive program's `--log` file and
prints how the sideways error went.

## Following a path with MPC

LQR works out one turn rate as if any turn rate could be had, and the
follower clips it to the 6.2 deg/s there is. Model predictive control (MPC)
asks the same question with the limits as part of it
(`src/control/path_mpc.hpp` has the maths and the solver):

```bash
./build/kobuki_drive_cmd follow mpc 15   # MPC steers the paths that follow; the nose
                                         #   stays within 15 degrees of the path
./build/kobuki_drive_cmd follow mpc 15 0.26   # the same, and the plan is told that the
                                         #   robot's turning is 0.26 s late (see below)
./build/kobuki_drive_cmd follow lqr      # back to LQR
./build/kobuki_drive_cmd follow          # says which
```

- **The same model, weights and cost as the LQR.** `lqr 0.02 20` sets the
  weights for both, so the two can be compared on the same path.
- **A plan, made again on every packet.** MPC chooses the turn rates for the
  next 30 steps of 0.2 s (6 s) that make the cost smallest, sends the first,
  and plans again 20 ms later from where the robot then is.
- **The limits are in the plan.** The turn rate there is: never exceeded.
  How far the nose may swing off the path's direction (`SWING_DEG`, 1 to 80,
  40 unless said): held, except that a robot already pointing further off
  than that is allowed the time that turning back flat out takes. And the
  path's curvature where the robot will be, so a bend that begins in 3 s is
  already planned for.
- **MPC is LQR that knows the limits.** What the drive costs after the 6 s
  is priced with LQR's own cost-to-go, so when no limit is in the way the
  two give the same turn rate. A test checks that.
- **The solver is in this repository.** The plan is a quadratic program
  with 30 unknowns and 120 limits. It is solved by a primal-dual interior
  point method (Mehrotra's predictor-corrector) in about 6 to 13 iterations:
  no library, no memory allocated, at most 30 iterations. A packet whose plan
  is not finished is steered by the LQR law, and the path's summary counts
  those (`fallbacks=`).
- **Every stop of the drive program applies, unchanged.** MPC replaces only
  the line that works out the turn rate. The wheel limits, the stops, the
  watcher's "clear", waiting for the watcher and giving up when lost are the
  same code for both controllers.

In simulation (`extras/astra_drive/path_sim.sh mpc`, the same floor robot),
a line 2 m long and 10 cm to the right with keen weights (`lqr 0.02 20`):

| Steered by | Swing | Within 1 cm after | Past the line | Turn rate at its limit |
| --- | --- | --- | --- | --- |
| LQR | 24.7 degrees | 31 cm (8.9 s) | 1.8 mm | 4.1 s |
| MPC, swing up to 40 | 24.4 degrees | 31 cm (8.9 s) | 1.9 mm | 4.0 s |
| MPC, swing up to 15 | 15.0 degrees | 40 cm (11.2 s) | 1.0 mm | 2.5 s |

![Sideways error, heading and turn rate for LQR and MPC on the same line, simulated](docs/mpc_vs_lqr_sim.png)

Without a swing limit MPC drives almost exactly like the clipped LQR here.
At 6.2 deg/s and 3.75 cm/s the clipped LQR is already close to the best
there is, and the same holds on the line, arc, line path. The difference
shows further from the path: from 20 cm off with the same weights, LQR is
at the turn limit for 11 s, reaches 1 cm after 59 cm and passes the line by
12 mm; MPC reaches 1 cm after 40 cm and passes it by 8 mm. What MPC adds on
every path is the swing limit as a number that is held. On 2026-12-27 a
cabinet and a couch beside the path stopped the LQR drives that swung 18
and 27 degrees.

### On the robot

Driven on 2026-12-27 on the lab carpet with keen weights (`lqr 0.02 20`),
after one run with the wheels off the floor. The logs are in the project's
files (`mpc_run1` to `mpc_run5`). Positions are the robot's own estimate;
nothing was measured with a tape.

| Run | Result |
| --- | --- |
| 2 m line 10 cm to the right, narrow aisle, swing up to 15 | swing 15.5 degrees; the side check stopped it after 24 cm with the couch 27.5 cm from the centreline (limit 30 cm) |
| the same, swing up to 8 | finished, no stops: swing 8.3 degrees, within 1 cm after 67 cm (18 s), not past the line, ended 0.5 mm off |
| 1.5 m line 10 cm to the right, open area, no swing limit | swing 26.0 degrees, within 1 cm after 30.3 cm (8.6 s), past the line by 1.1 mm, 3.9 s at the turn rate limit |
| keen LQR on that line, the same afternoon | swing 26.6 degrees, within 1 cm after 29.9 cm (8.5 s), past the line by 1.2 mm, 3.9 s at the limit |
| 30 cm, a 45 degree arc of 1 m radius to the right, 30 cm | 138.3 cm in 37.3 s, largest sideways error 0.5 mm, ended at the same point as the LQR curve |

So the floor agrees with the simulation. Without a swing limit MPC and the
clipped LQR drive alike. With one, MPC took the narrow aisle where keen LQR
(a 22 degree swing) was stopped by the couch, at the price of 67 cm instead
of 30 cm to reach the line.

Working out one turn rate takes 0.8 to 1.0 ms typically on the robot's
Celeron and 2.4 ms at worst over the five runs, in a control period of
20 ms (0.07 ms on a 2.1 GHz Xeon). The solver took 6 to 12 iterations, and
no packet was left to the LQR law. Every path's summary prints the time
(`step_us=mean/max`).

### The turning lag

In both runs with a swing limit the nose went past it: 15.5 degrees for 15,
8.3 for 8. The plan takes a turn rate as had the moment it is asked for.
The robot's is not. Fitted to six floor runs (LQR and MPC), the turn rate
of the wheels follows what the controller asked for like a 0.18 s lag after
0.08 s in which nothing happens, about a quarter of a second late in all.
A plan that does not know this turns back a quarter of a second late.

`follow mpc SWING_DEG LAG_S` (or `--mpc-lag`) tells it. MPC then plans from
where the robot will be once the turning already under way has played out,
instead of from where it is now: the heading error plus `LAG_S` times how
fast the heading error is changing at this moment (measured from the gyro
heading over the last three packets), and the sideways error likewise. For
a robot whose turn rate follows the command with a plain lag that is the
same control problem exactly, so the plan and the solver are unchanged.
`src/control/path_follower.hpp` has the reasoning. `LAG_S` is 0 unless
said, which is the plan exactly as it was driven above; LQR does not use it.

In simulation the base can be made to turn as late as the real one
(`fake_kobuki --floor-lag`; `path_sim.sh lag` runs this). The same 2 m line
10 cm to the right with keen weights, on that robot:

| Swing limit | Plan as first driven (lag 0) | Plan told of the lag (0.26 s) |
| --- | --- | --- |
| 15 degrees | swing 15.3, within 1 cm after 40.6 cm (11.3 s), past by 1.0 mm | swing 15.0, within 1 cm after 41.1 cm (11.5 s), past by 1.1 mm |
| 8 degrees | swing 8.4, within 1 cm after 67.2 cm (18.3 s), past by 0.2 mm | swing 8.0, within 1 cm after 67.7 cm (18.4 s), past by 0.3 mm |

What it buys is the swing limit held to the number that was asked for.
Nothing else changes by more than half a centimetre or a fifth of a second.
It is not sensitive to the number: told 0.26 s, a simulated robot with no lag, half
the lag or one and a half times the lag stays within 0.02 degrees of its
limit on a line. Without a swing limit there is nothing for it to improve.
It has not been driven on the real robot yet.

## Following a path with a neural network that copies LQR or MPC

MPC makes a plan of 30 turn rates on every packet and sends one of them. But
the one it sends is a fixed function of what it is given: the two errors,
the path's bends ahead and the swing limit. A function can be learned. A
small network trained on the controller's own answers ("imitation learning",
"behaviour cloning": the controller is the teacher, the network the student)
steers in its place (`src/control/path_policy.hpp`):

```bash
./build/kobuki_drive ... --policy-dir models   # reads the two networks once, at the start
./build/kobuki_drive_cmd lqr 0.02 20           # the weights they were trained for
./build/kobuki_drive_cmd follow nn lqr         # the network that copies LQR steers the paths that follow
./build/kobuki_drive_cmd follow nn mpc 15      # the one that copies MPC, swing held to 15 degrees
./build/kobuki_drive_cmd follow nn mpc 15 0.26 #   and told of the turning lag, as MPC can be
./build/kobuki_drive_cmd follow mpc 15         # back to MPC itself
```

- **The network.** Feed-forward, two hidden layers with `relu`, one output:
  the turn rate as a share of the turn rate there is. 32 units a layer for
  the copy of LQR (1473 numbers), 64 for the copy of MPC (4993). `relu` was
  not picked at random: the answer of an MPC with a quadratic cost and
  linear limits is piecewise linear in where the robot is, and a `relu`
  network is a piecewise linear function.
- **What it is given.** Eleven numbers: sideways error, heading error, the
  path's curvature here and in MPC's first planned step, its mean curvature
  in each of the six seconds MPC plans over, and the swing limit. That is
  everything the teachers' answers depend on, once the weights, the speed
  and the turn rate limit are fixed. Those are written in the network's file.
- **The same place in the code as MPC.** The network replaces only the line
  that works out the turn rate. The follower clips its answer to the turn
  rate there is, as it clips LQR's, and the wheel limits, the stops, the
  watcher's "clear", waiting for the watcher and giving up when lost are the
  same code for all three.
- **It steers only what it was trained for.** `follow nn` is refused, with
  the reason, if the weights (`lqr`), the speed, the turn rate limit or the
  swing limit are not the ones in the network's file (weights `0.02 20`,
  swing 5 to 40 degrees). So is a path, if they were changed afterwards.
- **Outside what it has seen, LQR steers.** The file records the range of
  errors and curvatures the network was trained on (30 cm, 60 degrees). A
  packet outside it, or one where the network's answer is not a number, is
  steered by the LQR law and counted in the path's summary (`fallbacks=`).
- **No library on the robot.** The network is a text file of numbers and
  one short loop of C++: no memory allocated, fixed loop bounds.

### Training

`extras/path_policy/train.sh` goes from nothing to `models/path_policy_lqr.txt`
and `models/path_policy_mpc.txt` in about ten minutes on four cores, without
a graphics card. It needs Python with numpy and PyTorch, on a laptop or
desktop; the robot needs neither.

1. **Ask the teacher at a million random places** (`path_policy_data
   --samples`). The places cover the whole range, at every size of error
   from millimetres up, with straight paths, arcs and joints between them
   ahead. The teacher is the same C++ the robot runs, so the network learns
   what `kobuki_drive` would have done, not a re-implementation of it.
2. **Train** (`python/train_path_policy.py`). Where the teacher says "flat
   out" any answer at or beyond the limit is right, so the loss counts only
   an answer short of the limit there (the script's header has the detail).
3. **Three times: let the network drive, and ask the teacher about the
   places it got to** (`path_policy_data --rollouts`; this is "DAgger",
   dataset aggregation). A network trained only on places the teacher goes
   never sees where its own small errors take it. 400 random paths a round
   on a simple simulated robot, half of them with the turning lag, with a
   knock off course now and then.

### How well it copies

Against the teacher at 200 000 fresh random places, as a share of the turn
rate limit (6.2 deg/s), by `path_policy_data --check`:

| Network | Typical error (rms) | 99 in 100 under | Worst |
| --- | --- | --- | --- |
| copy of LQR | 0.08% | 0.26% | 14% |
| copy of MPC | 0.21% | 0.69% | 12% |

The worst places are far from the path with two tight arcs joining just
ahead, which a drive rarely meets. With a straight path ahead the worst is
1.3% for the copy of LQR and 6.7% for the copy of MPC. Neither network
turns the other way than its teacher anywhere the teacher asks for more than
a fifth of the turn rate. On the places along 200 fresh drives of its own,
the copy of MPC is off by 0.17% typically; before the three rounds of its
own drives it was 0.45%.

Driven by the whole drive program in simulation (`extras/astra_drive/path_sim.sh
nn`, the floor robot), the line 2 m long and 10 cm to the right with keen
weights:

| Steered by | Swing | Within 1 cm after | Past the line | Working out one turn rate |
| --- | --- | --- | --- | --- |
| LQR | 24.7 degrees | 31.2 cm (8.9 s) | 1.8 mm | 1 us |
| its copy | 24.7 | 31.2 cm (8.9 s) | 1.8 mm | 4 us |
| MPC, swing up to 15 | 15.0 | 40.4 cm (11.2 s) | 0.9 mm | 66 us |
| its copy | 15.0 | 40.4 cm (11.2 s) | 1.0 mm | 9 us |
| MPC, swing up to 8 | 8.0 | 67.1 cm (18.2 s) | 0.2 mm | 73 us |
| its copy | 8.0 | 67.1 cm (18.1 s) | 0.2 mm | 8 us |

![Each controller and its network copy on the same line, simulated](docs/network_copies_sim.png)

The two drives of each pair are never more than 0.1 mm apart, which is the
log's resolution. No packet was left to LQR. The copy of MPC holds the swing
limit to a tenth of a degree, on the robot that turns late too once it is
told of the lag (15.0 and 8.0 degrees, like MPC). The times are on a 2.1 GHz
Xeon: the network answers in about an eighth of the time MPC's plan takes.
On the robot's Celeron the same simulation gave 14 us for the copy of LQR
(LQR itself 3 us) and 30 us for the copy of MPC (MPC itself 0.8 ms).

What this result is, and is not:

- **The copy is this good because the problem is small.** Eleven inputs,
  one output, a teacher that answers a million questions in five seconds
  and is never wrong. A network that learns from camera pictures has none
  of those.
- **The network does not keep MPC's promises, it repeats MPC's answers.**
  MPC's turn rate limit is enforced by the follower's clip. Its swing limit
  is held only as closely as the network copies. Here that is a tenth of a
  degree, but nothing proves it for every place.
- **A copy cannot be better than its teacher.** It drives like LQR or MPC
  with these weights at this speed, and has to be trained again for others.
  A controller trained against a model of the robot instead of against a
  teacher is the step after this.
- **On the robot it has driven five paths, once each.** They are below.
  The controllers' own drives were two days earlier, so a gap between a
  network and its controller there is partly the robot not repeating itself.

### On the robot

2026-12-29, lab carpet, 0.0375 m/s, keen weights (`lqr 20 20`), build
`42f0a46`. Each network drove a path its controller had driven on
2026-12-27, from the same place. Distances and angles are the robot's own
estimate from its wheels and gyro. Nothing was measured with a tape.

| Path | Steered by | Swing | Within 1 cm after | Past the line | Working out one turn rate |
| --- | --- | --- | --- | --- | --- |
| Line 1.5 m, 10 cm to the right, open area | LQR | 26.6 degrees | 29.9 cm | | |
| | its copy | 26.4 | 30.1 cm (8.5 s) | 1.1 mm | 15 us |
| The same line | MPC | 26.0 | 30.3 cm (8.6 s) | 1.1 mm | 0.8 ms |
| | its copy | 26.3 | 30.4 cm (8.6 s) | 1.1 mm | 31 us |
| Line 2 m, 10 cm to the right, aisle | MPC, swing up to 8 | 8.3 | 66.8 cm (18.0 s) | 0.0 mm | 0.8 ms |
| | its copy | 8.4 | 67.1 cm (18.1 s) | 0.4 mm | 30 us |
| Line 1 m, 5 cm to the left, wheels up | MPC, swing up to 15 | 14.5 | | | 0.8 ms |
| | its copy | 14.3 | 21.8 cm (6.0 s) | 0.8 mm | 31 us |

![Each controller and its network copy on the robot](docs/network_copies_robot.png)

On the line, the 45 degree arc of 1 m radius to the right and the second
line, MPC was never more than 0.5 mm from the path and its copy never more
than 0.7 mm. Both ended 1.217 m ahead and 0.503 m to the right after
138.3 cm in 37.3 s. The copy ended 0.35 degrees off the path's direction,
MPC 0.09 degrees. That is the largest difference of the day.

- **The network steered every packet.** 10 017 packets over the five paths,
  none left to LQR, no fault, no safety stop, no pause by the watcher.
- **Each copy's drive lies on its controller's.** Laid over each other in
  time, the sideways errors of the two drives are never more than 0.5 mm
  apart (LQR), 0.3 mm (MPC), 1.1 mm (MPC with the swing limit of 8) and
  0.4 mm (the curve).
- **The swing limit of 8 degrees was overrun by 0.4 degrees, MPC's by
  0.3.** That is the turning lag (above), which neither was told of here.
- **The network's time is the same on every packet.** 30 us typically and
  at most 151 us for the copy of MPC, where MPC took 0.8 ms typically and
  up to 2.4 ms.

The logs are `nn_run*.csv`, rows N1 to N5 of the runs index. The figure is
from them and the controllers' logs:

```bash
extras/path_policy/plot_copy.py --seconds 30 --title "..." nn_run2_floor_lqr.csv robot.png \
    "LQR:lqr_runB2_keen_20_20_line150_-10_drive.csv@3:1" \
    "MPC:mpc_run4_open_keen_noswinglimit_line150_-10_drive.csv@3:nn_run3_floor_mpc40.csv@1" \
    "MPC, swing up to 8:mpc_run3_floor_keen_swing8_line200_-10_drive.csv@2:nn_run4_floor_mpc8.csv@1:8"
```

## Following a path with a network trained through a model of the robot (DPC)

The copies above can be no better than LQR and MPC, and MPC plans with a
robot that does as it is told at once. The real one turns a quarter of a
second late. The twin in [docs/twin.md](docs/twin.md) is a model fitted to
the robot's own logs that knows this. A controller can be trained through
it directly, with no controller to copy: drive the twin, charge every drive
MPC's cost and limits, trace the charge back through every step to the
network's weights, move them, repeat. That is differentiable predictive
control (DPC). [docs/dpc.md](docs/dpc.md) has the method, the choices and
all the numbers.

```bash
./build/kobuki_drive ... --policy-dir models   # reads path_policy_dpc.txt with the copies
./build/kobuki_drive_cmd lqr 0.02 20           # the weights it was trained for
./build/kobuki_drive_cmd follow nn dpc 15      # it steers the paths that follow, swing held to 15 degrees
```

- **The same network, with the same inputs, in the same place, under the
  same checks** as the copies: 64 units a layer, clipped to the turn rate there is, refused for
  other weights or a swing limit outside 5 to 40 degrees, LQR in its place
  outside the range it was trained on, every stop unchanged.
- **It is told no lag and takes none** (`follow nn dpc 15 0.26` is
  refused). What to do about the robot turning late is part of what it
  learned from the twin.
- **Trained off the robot** by `python/dpc/train_dpc.py` (numpy and
  PyTorch, about an hour on four cores).
- **A second one is there to try**, `models/dpc_turn_rate/`, which is also
  given how fast the heading error is changing (measured from the gyro
  heading as MPC's lag option measures it). In simulation it is no better.
  `--policy-dir models/dpc_turn_rate` drives with it.

**It has not driven the robot yet.** What simulation says (all of it in
[docs/dpc.md](docs/dpc.md), from `python/dpc/compare.py` and
`extras/astra_drive/path_sim.sh dpc`), on the 2 m line started 10 cm to the
side, on the twin's fitted lag:

| Steered by | Swing limit 15: largest swing | within 1 cm after | Swing limit 8: largest swing | within 1 cm after |
|---|---|---|---|---|
| MPC | 15.5 | 40.4 cm | 8.5 | 67.1 cm |
| MPC, told of the lag (0.26 s) | 15.0 | 40.9 cm | 8.0 | 67.5 cm |
| the network trained through the twin | 14.8 | 42.0 cm | 8.0 | 69.7 cm |

- **It keeps the swing limit on a robot that turns late without being told
  the lag**, on the twins and on the drive program's simulated floor robot,
  which is a model it was not trained through (14.7 and 7.8 degrees there).
  A network trained without a twin goes 2 to 3 degrees past.
- **It is a little more careful than MPC and so a little later**: 1 to 3 cm
  further along before it is within 1 cm, and 0.5 to 3% more of MPC's cost.
  Without a swing limit the two cost the same.
- **A controller with a memory (a small GRU) is half as far behind MPC**,
  in Python so far; the drive program cannot run it yet.
- **One pass of the network takes microseconds**, as for the copies; MPC
  plans for about a millisecond on the robot.

## The drive log as data

`kobuki_drive --log FILE` writes one row per packet from the base (50 a
second) while the robot is driving or coming to rest. `drive.sh start`
keeps the log of the previous start under `~/tools/drive/logs/`. The
columns, for anyone fitting a model of how the robot moves:

| Columns | What |
| --- | --- |
| `t_s`, `base_ms` | this computer's clock since the program started, and the base's own |
| `move`, `kind` | which move, and `f` forward, `t` turn, `m` by hand, `p` path |
| `cmd_speed_mm_s`, `cmd_radius_mm` | the command as sent on the wire |
| `v_target_mm_s`, `w_target_deg_s`, `v_asked_mm_s`, `w_asked_deg_s` | what the controller wanted, before the wheel speed correction |
| `left_encoder`, `right_encoder`, `left_pwm`, `right_pwm` | raw from the base |
| `left_mm_s`, `right_mm_s` | wheel speeds from the encoders |
| `gyro_heading_deg`, `gyro_rate_deg_s`, `encoder_heading_deg` | heading and turn rate, gyro offset removed |
| `x_mm`, `y_mm` | where the robot thinks it is since the program started (wheels and gyro) |
| `battery_dv`, `left_10ma`, `right_10ma` | battery in tenths of a volt, motor currents in 10 mA |
| `nearest_mm`, `left_room_mm`, `right_room_mm` | what the obstacle watcher reported |
| `fault_bits`, `state` | bumper, cliff and so on; `r` driving, `w` stopped and waiting for the watcher, `z` sending zero |
| `cross_track_mm`, `along_mm`, `heading_error_deg` | following a path: the errors the controller saw |
| `follower`, `plan_iterations`, `step_us` | `l` LQR, `m` MPC or `n` a network, solver iterations (negative: LQR steered that packet; a network's packets have 0, or -1 where LQR steered), time to work out the turn rate |

Why a move stopped is in the program's output (`drive.log`), by move number.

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
