# Astra obstacle watcher and step-drive helpers

These files are **not part of the runtime** and are not built by CMake. The
watcher and the capture tool depend on Orbbec's OpenNI SDK (not included, not redistributed here) and on a
fixed layout on the robot's computer: the scripts expect themselves in
`~/tools`, the SDK unpacked under `~/orbbec-openni`, and the runtime built in
`~/turtlebot2i-runtime-wip/build`.

Two things connect them to the runtime. The watcher is built against two
header-only files in the runtime's `src/` folder
(`perception/depth_clearance.hpp` for the depth arithmetic, which is unit
tested there on drawn scenes, and `control/clearance_message.hpp`). And at
run time it sends that 16-byte UDP message to 127.0.0.1:47800 for every depth
frame. Any other depth source could send the same message.

| File | What it does |
|---|---|
| `astra_guard.cpp` | Obstacle watcher. Fits the floor from the depth image, watches a strip 0.5 m wide ahead, and says clear or not clear 30 times a second. Also reports the room on each side: the sideways distance from the robot's centreline to the nearest thing left and right of the strip, up to 1.2 m ahead. Not clear also covers a blanked view, stale frames and a moved camera. It only takes a surface for the floor if it lies where the floor has to be for the camera's mounting (`--camera-height 0.34`, `--camera-tilt-down 6.5`, within 5 cm and 4 degrees; `--propped` for a wheels-up session), and refuses to start otherwise. When the floor it found stops reading as it did, it says not clear, keeps looking, and carries on by itself once it has a floor that fits again. |
| `guard_build.sh`, `guard_try.sh` | Build the watcher against the SDK and the runtime's headers, and run it briefly. |
| `astra_ir.cpp`, `ir_build.sh` | Prints the Astra's infrared gain and exposure and can step through a list of values, measuring how much of the image has a depth reading at each (`astra_ir --gain 8,16,32,64`). For finding out whether the dark carpet reads better with more gain. Puts the first value back. No motion; the watcher must be stopped while it runs. Never run with the camera yet. |
| `astra_capture.cpp`, `astra_run.sh` | Grab depth and colour frames to check the camera. |
| `astra_png.py`, `astra_floor.py`, `side_gap.py` | Turn a snapshot into a picture, analyse the floor fit, and print the room on each side of the path. Python standard library only. |
| `drive.sh` | Starts the watcher and the long-running drive program (`kobuki_drive`), then asks it for moves: `start`, `look`, `fwd CM`, `go CM`, `left DEG`, `right DEG`, `stop`, `status`, `release`, `lock`, `end`. Moves need the watcher clear, no stop file, an explicit release since boot, and no safety stop waiting to be cleared. 60 s motion budget per start. |
| `drive_sim.sh`, `fake_watcher.py` | Tests of `kobuki_drive` against `fake_kobuki`, with no robot and no camera: the floor drive's path, small turns, steps run together, and every stop and lock. `B=path/to/build drive_sim.sh`. |
| `sim/OpenNI.h` | A stand-in for the SDK's header that plays drawn scenes (floor, boxes, camera height and tilt, changing over time) as depth frames. `drive_sim.sh watcher` builds the real `astra_guard.cpp` against it and runs it with the drive program: a box appearing and leaving, a table leg beside the path, start-up on a bag, a knocked camera, a platform. No colour stream, and none of the real camera's noise or holes. |
| `step_sim.sh`, `closed_loop_sim.sh` | The earlier tests of the single-move tool, `kobuki_wheel_test`. |

What the side reading cannot do: the Astra sees about 58 degrees and nothing
nearer than 0.6 m, so a point 30 cm to the side is in view from about 0.55 m
ahead and one 50 cm to the side from about 0.9 m. Nothing directly beside the
robot is ever seen. The drive program stops a forward move when a side
reading is under 30 cm (`kobuki_drive --side-min`); `drive.sh status` prints
both readings.

The first floor drive (2026-12-24, one program run per step) found: turns
below about 8 degrees did nothing, a 10 degree turn gave about 9, straight
steps crept left by up to a degree, and the watcher did not check the sides.
`kobuki_drive` and the side readings are the fixes.

The first session with `kobuki_drive` (same day, wheels up, then 2.4 m on the
floor) found three more things, fixed here:

- `drive.sh start` never started the drive program, because its check for a
  running one always passed.
- Propped up with a bag in view, the watcher fitted the bag and called it the
  floor (camera "0.056 m" above it; on the floor it read 0.341 m, measured
  33 cm). The obstacle stop depends on that fit. It now has to match the
  mounting, or the watcher does not start and says what it measured.
- When the bag was taken away the watcher said "camera moved" for good and
  had to be restarted. It now looks for the floor again by itself and stays
  not clear until it has one that fits.

What it will not do: take up a new floor that is more than 5 cm or 4 degrees
from where the mounting puts it. From depth alone a camera that has moved
and ground ahead at another level (a platform, a drop) look the same, so
anything further out stays not clear until someone looks. A wheels-up
session (`--propped`) is looser, 0.25 to 0.60 m and 2 to 20 degrees, because
the prop's height is not known; there the watcher only keeps the wheels from
spinning at a blocked view. So end the session before the robot goes down on
the floor, and start it again there.

Two more findings from that day are open:

- **The carpet reads blind.** Where the floor drive ended, 52 to 59% of the
  watched floor had no depth reading with nothing in the way (the limit is
  50%), and a recorded drive stopped itself for it after 1.07 m. The dark
  stripes of the carpet return too little infrared at the camera's shallow
  angle. Tilting the camera down (it now fits as 4.4 degrees down, 0.340 m
  up) helped in one place and not in another, so the rule itself has to
  tell carpet dropout from a blocked view. That is not done here: the limit
  and the rule are unchanged. What is done: the mounting is given to the
  watcher as `CAM_HEIGHT` and `CAM_TILT` in `drive.sh` (`--camera-height`,
  `--camera-tilt-down`), it will not start more than 4 degrees or 5 cm off
  them and says what it measured, and the floor fit takes its image rows
  from the mounting, so a camera tilted well down (where the lowest rows
  are nearer than the 0.6 m the Astra can measure) still fits.
- **The watcher used 94 to 97% of one core.** Its own arithmetic is about
  0.3 ms a frame (1% of a core on the machine this was written on), so the
  load should be in the camera library's threads. Every 30 s the watcher now
  prints its processor use split into its own loop and the library's
  threads, and `--no-colour` turns the colour stream off to see what that
  costs. Nothing is cut yet: that waits for those numbers from the robot.

These watcher changes have run on drawn scenes only (unit tests, and the
real watcher program through `sim/OpenNI.h`), never with the camera. On the
robot the watcher has to be rebuilt (`guard_build.sh`).
