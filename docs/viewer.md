# Live viewer

A window onto the running robot, in the spirit of RViz but with no ROS: the
camera picture, the map the robot has built, the path it has driven, the
depth camera's points in 3D and a model of the robot, all updating live.

The viewer runs in a web browser on the laptop. The robot's computer (the
NUC) only sends data.

```
            on the NUC                                   on the laptop
┌────────────────────────────────────────────┐        ┌──────────────────┐
│ drive program ──▶ /tb_base   ─┐            │        │                  │
│ (real-time)       shared      ├▶ viewer_   │  Wi-Fi │  web browser     │
│ Astra watcher ──▶ /tb_depth  ─┤  bridge ───┼───────▶│  viewer/app.js   │
│                   /tb_colour ─┘  (low      │  one   │  draws it all    │
│                   memory         priority) │  way   │                  │
└────────────────────────────────────────────┘        └──────────────────┘
```

## Try it without the robot

```bash
cmake -S . -B build && cmake --build build -j
./build/telemetry_sim &          # a pretend robot driving round a pretend room
./build/viewer_bridge --www viewer
```

Open <http://localhost:8080>. Drag to orbit, right-drag to pan, scroll to
zoom. `F` toggles following the robot, `T` looks straight down, `R` resets
the view. The checkboxes on the left switch each layer on and off.

## Use it with the robot

On the NUC, start the bridge next to the drive program (`kobuki_drive`) and
the Astra watcher (`astra_guard`). The order does not matter, and the bridge
can be started and stopped at any time:

```bash
./build/viewer_bridge --www viewer --cpu 0
```

On the laptop, open `http://<the NUC's address>:8080` (find the address with
`hostname -I` on the NUC). Both must be on the same network. Nothing needs
to be installed on the laptop; any current browser on Windows, macOS or
Linux works.

The watcher is built outside CMake, so rebuild it once with
`extras/astra_drive/guard_build.sh` to get the version that shares its
frames. Run the drive program and the watcher as the same user each time:
the shared memory belongs to whoever created it first.

Options:

| Option | Default | Meaning |
|---|---|---|
| `--port N` | 8080 | Port the page and data are served on |
| `--www DIR` | `viewer` | Folder holding `index.html` |
| `--cpu N` | not pinned | Keep the bridge on one core. Use one the control thread is not on (the control thread uses core 1) |
| `--camera-fps N` | 10 | Colour pictures per second sent to viewers |
| `--depth-fps N` | 5 | Depth frames per second sent for the 3D points |
| `--jpeg-quality N` | 70 | 1 to 100 |
| `--lens-forward M`, `--lens-left M` | 0 | Where the Astra's lens is on the robot, from the centre between the wheels. Measure it once with a ruler |
| `--no-map` | mapping on | Do not build the map |
| `--save-map FILE.pgm` | off | Write the map as a picture when the bridge stops |
| `--prefix NAME` | `tb` | Read `/NAME_base` etc. instead; matches the same option of `telemetry_sim` |

## What each part of the screen shows

- **3D view.** The robot model sits at the position the robot has worked out
  for itself, on a 1 m grid whose origin (the small axes) is where the drive
  program started.
  - *Global map*: light floor = seen to be free, white = obstacle, dark =
    not seen yet. *Map walls in 3D* stands a short block on each obstacle
    cell.
  - *Driven path*: the green line.
  - *Depth points*: what the depth camera measures right now. Orange points
    are at a height the robot would hit, grey ones are floor, blue ones are
    above the robot.
  - *Camera view*: the blue pyramid is what the lens can see.
  - *Obstacle strip*: the lane the obstacle watcher guards, green when clear
    and red when blocked, with a bar at the nearest thing in it.
  - *Target heading*: during a move, an orange arrow along the direction the
    drive program is steering to.
- **Camera.** The colour picture, or the depth image in false colour.
- **Robot, Safety, Link.** Battery, speed, position, what the drive program
  is doing (idle, forward with the distance left, turning with the angle
  left, locked), bumper / cliff / wheel drop sensors, latched stops, what the
  obstacle watcher says ahead and to each side, and how old the data is. The model turns translucent when the data stops arriving.

## Simulation or the real robot

The simulation scripts run the real drive program against a pretend base
(`fake_kobuki`), and that drive program publishes to the same shared memory
as it does on the robot. Run one on the NUC and the viewer shows the pretend
robot. So that nobody takes it for the real one:

- The drive program marks what it publishes as simulated when its `--port`
  is a pseudo terminal (`/dev/pts/...`), which is what a pretend base gives
  it. `telemetry_sim` always marks its data.
- The viewer then shows a purple "Simulation, not the real robot" badge in
  place of "Live", a banner across the top of the 3D view, and "(simulated)"
  beside the battery voltage (a pretend Kobuki always reports 16.0 V). The
  camera panel says "This simulation has no camera" when there is none.
- When the data changes from simulated to real or back, the bridge throws
  away the map and path and starts them again, because the two do not share
  a floor.

A drive program built before this change does not set the mark, so its
simulations still look real. Rebuild it together with the bridge.

## How the data gets there

1. **Shared memory, not messages** (`src/telemetry/shm_topic.hpp`). The
   drive program and the watcher each write their newest value into a block
   of shared memory. Writing is a sequence lock: bump a counter, copy, bump
   it again. No system call, no lock, no waiting, so it is safe on the
   real-time thread. A camera frame is copied exactly once.
2. **The bridge** (`tools/viewer_bridge.cpp`) is a separate, low-priority
   process that maps that memory read-only. It can start, stop or crash
   without the drive program or the watcher noticing.
3. **WebSocket to the browser** (`src/telemetry/web_server.*`,
   `viewer_protocol.hpp`). Small things go as JSON text 20 times a second;
   the picture (JPEG), depth, map changes and path go as binary. A viewer on
   a slow link gets fewer pictures, never a growing delay.

The link is one-way. The bridge ignores everything a browser sends, so
nothing on the network can drive the robot through it. Anyone on the same
network can watch, though: there is no password. Driving from the keyboard
goes through a separate program with its own page and its own guard
(docs/teleop.md); the viewer shows "steered by hand" while it is in use.

## How the map is made

`src/mapping/` turns each depth image into a map update, 10 times a second:

1. `depth_scan.*`: every depth pixel becomes a 3D point. Using the floor
   plane the watcher measured at start-up, each point is floor, an obstacle
   (5 cm up to 60 cm above the floor) or neither. Points are grouped into 128
   beams by direction, giving the nearest obstacle and the clear distance per
   beam, like a laser scanner would.
2. `occupancy_grid.*`: a 25.6 m square of 5 cm cells centred on the start.
   Cells a beam passed through move towards "free", the cell where it ended
   on an obstacle moves towards "occupied". Evidence adds up, so one bad
   reading is outvoted and things that move away fade out.

Limits to know about:

- The map is drawn using the robot's own estimate of where it is (encoders
  and gyro). That estimate drifts, and nothing corrects it yet, so after a
  long drive walls seen a second time land a little off. Matching each scan
  against the map to cancel the drift is the next step.
- The Astra cannot measure nearer than about 0.6 m and does not see the
  floor close to the robot, so things that appear right in front of it are
  not mapped.
- The map covers 12.8 m in each direction from the start and is forgotten
  when the bridge stops, unless `--save-map` is given.

## What it costs on the NUC

The bridge prints its own cost every 5 seconds, for example
`viewers 1  cpu 7.3% of one core  sending 334 kB/s`. Measured on a
development machine with the simulator: about 2% of one core while mapping
with no viewer, about 7% with one viewer. The Celeron J3455 is slower, so
expect a few times that; run it once on the robot and read the line. With no
viewer connected it does no picture compression at all.

## How the real programs are connected

`kobuki_drive` and `astra_guard` publish through two small classes, one call
per value. The simulator uses the same two classes.

```cpp
// tools/kobuki_drive.cpp, once per packet from the base
tb::telemetry::BasePublisher telemetry;   // telemetry.open() once at start-up
telemetry.publish(state, status);         // BaseState and DriveStatus

// extras/astra_drive/astra_guard.cpp (the header is C++17, POSIX only)
tb::telemetry::CameraPublisher telemetry; // telemetry.open() once at start-up
telemetry.set_floor(floor.a, floor.b, floor.c);                    // after the floor fit
telemetry.set_watcher(clear, reason, nearest_mm, left_mm, right_mm);  // each verdict
telemetry.publish_depth(depth.data(), 640, 480, kFocalPx);         // each depth frame
telemetry.publish_colour(colour.data(), 640, 480);                 // each colour frame
```

Publishing can never stop either program. If the shared memory cannot be set
up, `open()` returns false, the program prints one note and every later call
does nothing. Only one program may publish a topic at a time; a second one
is refused at `open()`, so the simulator cannot take over the real robot's
topics by mistake.

Checked so far: `kobuki_drive` against the simulated base (`fake_kobuki`),
five moves, with the viewer's position ending within 1 mm and 0.2 degrees of
the simulator's own truth. `astra_guard` with these calls has been compiled
against a stand-in for the camera SDK's header but not yet run with the
camera, which needs the robot.

## The robot model

`viewer/robot_model.js` builds this particular TurtleBot 2i from simple
shapes, after photos of the real robot: the Kobuki base, the black
perforated plates on their posts, the NUC on the base, the LiPo battery
poking out at the front right, the USB hub and voltage display, the Astra
looking out through the slot in its shelf, and the RealSense and Creative
cameras on the top plate. It is a likeness, not CAD. Bought parts have their
real sizes; where each one sits is read off the photos, so expect it to be
right to a few centimetres. The Astra's shelf is set so that its lens comes
33 cm above the floor, as measured.

The wheels turn at the measured wheel speeds, and the Astra is raised and
tilted to what the watcher measured.

Two parts are not on the robot today and are hidden until you tick them
under "Parts not fitted yet":

- **Jetson case.** The finned aluminium case for the Jetson Xavier. There is
  no room for it between the lower shelves in the model, so it is shown on
  the top plate behind the cameras. To move it, change the one
  `jetson.position.set(...)` line in `buildRobot()`.
- **Arm.** The Pincher arm as a proper chain of joints, ready to be posed
  from live joint angles once the arm is fitted and driven.

## Files

| Path | What |
|---|---|
| `src/telemetry/shm_topic.hpp` | Shared-memory topics: one writer, many readers |
| `src/telemetry/topics.hpp` | The three topics' data layouts |
| `src/telemetry/base_publisher.hpp`, `camera_publisher.hpp` | What the drive program and the watcher call |
| `src/telemetry/pose_integrator.hpp` | Position from wheel travel and heading |
| `src/telemetry/jpeg_encoder.*` | Baseline JPEG encoder, no dependencies |
| `src/telemetry/web_server.*` | HTTP file server and WebSocket push, no dependencies |
| `src/telemetry/viewer_protocol.hpp` | Byte layout of the messages to the browser |
| `src/mapping/` | Depth image to scan to occupancy grid |
| `tools/viewer_bridge.cpp` | The program that runs on the NUC |
| `tools/telemetry_sim.cpp` | A pretend robot and camera for testing |
| `viewer/` | The page: `index.html`, `app.js`, `robot_model.js`, `style.css` |
| `viewer/vendor/` | three.js 0.170 (MIT), checked in so no internet is needed |

The JPEG encoder's output was checked by decoding it with an independent
decoder (Pillow): a 640x480 camera frame at quality 70 comes back at 32.6 dB
PSNR in 45 kB, the same size Pillow itself produces at that quality.
