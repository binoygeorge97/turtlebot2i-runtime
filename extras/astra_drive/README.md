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
| `manual_sim.sh`, `hold_vel.py` | Tests like those of `drive_sim.sh`, for steering by hand (`vel` requests, docs/teleop.md): `hold_vel.py` plays a person holding a key. Driving, silence, refusals, every stop and lock. `B=path/to/build manual_sim.sh`. |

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

- **The carpet reads blind.** See "The blind rule on the lab's carpet"
  below. The mounting is now given to the watcher as `CAM_HEIGHT` and
  `CAM_TILT` in `drive.sh` (`--camera-height`, `--camera-tilt-down`; the
  camera was re-set to 4.4 degrees down that day), it will not start more
  than 4 degrees or 5 cm off them and says what it measured, and the floor
  fit takes its image rows from the mounting.
- **The watcher used 94 to 97% of one core.** Its own arithmetic is about
  0.3 ms a frame (1% of a core on the machine this was written on), so the
  load should be in the camera library's threads. Every 30 s the watcher now
  prints its processor use split into its own loop and the library's
  threads, and `--no-colour` turns the colour stream off to see what that
  costs. Nothing is cut yet: that waits for those numbers from the robot.

These watcher changes have run on drawn scenes only (unit tests, and the
real watcher program through `sim/OpenNI.h`), never with the camera. On the
robot the watcher has to be rebuilt (`guard_build.sh`).

## The blind rule on the lab's carpet

The watcher has to say "not clear" when it cannot see: a covered lens, or a
thing nearer than the Astra can measure (about 40 cm on this robot), which
returns no depth at all. Its first rule for that, **floor-share**, was: more
than half of the floor pixels that had a reading at start-up have none now.

On the lab's carpet that rule stops the robot with nothing there. The dark
parts of the carpet return no depth. In 13 recordings from 2026-12-24, 45 to
85% of the floor ahead had no reading, which pixels changed from second to
second and from place to place, and about a third never read in 15 s. More
infrared gain or exposure made no difference (`astra_ir`, 34 to 38% of the
floor ahead with a reading at every setting), and tilting the camera down
helped at one spot and not at another.

The second rule, **dark-stretch** (`--blind-rule dark-stretch`,
`BLIND_RULE=dark-stretch drive.sh start`), looks for what a thing too close
does and the carpet did not do in those recordings. A thing standing on the
floor blanks the image from the bottom edge upwards, across its whole width,
without one reading, for as long as it is there. The carpet's holes are
ragged: within a second, some pixel of nearly every image column reads. So:

- A pixel is dark when it has had no reading for one second.
- The view is blocked (reason 2) when a run of adjacent image columns is dark
  all the way up from the bottom edge. The taller the run, the narrower it
  may be. A run touching the left or right edge counts double.

  | Dark up to where the floor is | 1.3 m | 1.2 m | 1.1 m | 1.0 m | 0.9 m | 0.85 m | 0.8 m ahead |
  |---|---|---|---|---|---|---|---|
  | Columns needed, of the 320 looked at | 30 | 60 | 90 | 120 | 150 | 180 | 200 |
  | Widest on bare carpet in the recordings | 10 | 35 | 56 | 80 | 99 | 115 | 128 |
- The image is empty (reason 3) below 40% of pixels with a reading, instead
  of 10%. Bare carpet scenes had 56 to 77%; a box at 30 cm and a hand on the
  lens had 0 to 2%.
- The obstacle stop (reason 1, anything measured nearer than 0.80 m) is
  unchanged and comes first.

`floor-share` stays the default until the operator has agreed to the other.

### Both rules on the recordings

`build/watcher_replay` runs the watcher's own code over a recording with both
rules. "On the robot" is what the watcher said at the time (floor-share,
with the floor pixels it had picked at the start of the aisle).

| Recording | On the robot | dark-stretch |
|---|---|---|
| Nothing in front, 1.07 m down the aisle, three recordings (65 s) | not clear 82% of the time | clear throughout |
| Drive of 1.07 m (stopped itself, nothing there) | not clear in 69 of 387 frames | clear throughout |
| Drive at the start of the aisle (6 cm, two false stops) | not clear in 8 of 188 frames | clear throughout |
| Nothing in front, start of the aisle | not clear in 11 of 151 | clear throughout |
| Box 1 m ahead | clear, nearest 1000 mm | the same |
| Box 30 cm ahead | not clear, image empty | the same |
| Hand 5 cm from the lens | not clear, image empty | the same |
| Person standing 50 cm ahead | not clear, nearest 500 mm | the same |
| Dark jacket 80 cm ahead | not clear, nearest 750 mm | the same |
| Box slid from 1 m to touching | clear to 80 cm, obstacle from 70 to 40 cm, then empty | not clear in the same 418 of 601 frames (7 of them called empty instead of obstacle) |
| Bottle 30 cm ahead, lower than the camera | not clear 39% of the time | **clear throughout** |

The bottle is the one difference in the wrong direction, and neither rule
sees it for what it is: only its top is in the image, the floor-share rule
said "blind" for part of the time because the bottle and the carpet together
passed 50%, and it said the same with no bottle there.

### Things that were not recorded: drawn in

No recording has a low, wide thing too close in front (lower than the camera,
so it empties only the bottom of the image). `watcher_replay --add-object`
blanks the outline of such a thing in a carpet recording. Over five carpet
recordings and 54 sizes and places (3 to 30 cm wide, 20 to 100 cm tall, 20
to 40 cm from the lens, centred and off to a side), counting the frames each
rule called not clear once the thing was there:

- Wherever floor-share stopped in more than half of the frames, dark-stretch
  stopped in every frame. Floor-share did that in all five recordings for
  things at least 20 cm wide and 24 cm tall, 15 cm wide and 25 cm tall, or
  10 cm wide and 28 cm tall.
- Dark-stretch also stopped, in every frame of all five, for things
  floor-share stopped for in none or a few: 15 cm wide and 24 cm tall, 10 cm
  wide and 25 cm tall, narrow and tall (3 to 5 cm wide: a chair leg), and
  things 12 to 15 cm off to one side.
- Wide and 22 cm tall (20 to 30 cm wide): dark-stretch stopped in every frame
  in the four recordings at the present camera angle, floor-share in 0 to
  42% of frames.
- Neither stops reliably for the rest at 30 cm away: anything 20 cm tall or
  less, things 22 cm tall and narrower than 20 cm, 24 cm tall and narrower
  than 15 cm, or 5 cm wide and under 28 cm tall. Dark-stretch hardly ever
  stopped for those. Floor-share called 0 to 32% of those frames blind,
  where it called 0 to 17% blind with nothing there. So floor-share would
  stop for some of them some of the time, by the same looseness that stops
  it on bare carpet, and dark-stretch leaves them to the bumper.

### What dark-stretch gives up

- It answers up to one second later than floor-share when a thing appears
  too close, because a pixel has to stay dark for a second. From standstill
  that is at most 5 cm of travel, at full speed 10 cm. A view that empties
  (reason 3) and anything measured (reason 1) are still immediate.
- Its limits come from one afternoon on one carpet: 1.1 m of driving and
  about four minutes of still views at two spots. The widest dark run on
  bare carpet was 68% of its limit (80% with the bottle in view). Another stretch of carpet may do worse
  and stop the robot, which is the safe direction.
- A view with nothing in the camera's range ahead (a hall) can leave less
  than 40% of the image with a reading and will then read as empty.

Not on the robot yet. The replay ran at the recordings' 10 frames a second;
the camera gives 30, which can only add readings.
