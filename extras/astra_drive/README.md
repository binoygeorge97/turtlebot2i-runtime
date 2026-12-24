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
| `astra_guard.cpp` | Obstacle watcher. Fits the floor from the depth image, watches a strip 0.5 m wide ahead, and says clear or not clear 30 times a second. Also reports the room on each side: the sideways distance from the robot's centreline to the nearest thing left and right of the strip, up to 1.2 m ahead. Not clear also covers a blanked view, stale frames and a moved camera. |
| `guard_build.sh`, `guard_try.sh` | Build the watcher against the SDK and the runtime's headers, and run it briefly. |
| `astra_capture.cpp`, `astra_run.sh` | Grab depth and colour frames to check the camera. |
| `astra_png.py`, `astra_floor.py`, `side_gap.py` | Turn a snapshot into a picture, analyse the floor fit, and print the room on each side of the path. Python standard library only. |
| `drive.sh` | Starts the watcher and the long-running drive program (`kobuki_drive`), then asks it for moves: `start`, `look`, `fwd CM`, `go CM`, `left DEG`, `right DEG`, `stop`, `status`, `release`, `lock`, `end`. Moves need the watcher clear, no stop file, an explicit release since boot, and no safety stop waiting to be cleared. 60 s motion budget per start. |
| `drive_sim.sh`, `fake_watcher.py` | Tests of `kobuki_drive` against `fake_kobuki`, with no robot and no camera: the floor drive's path, small turns, steps run together, and every stop and lock. `B=path/to/build drive_sim.sh`. |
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
`kobuki_drive` and the side readings are the fixes. They are proven in
simulation only; on the robot the watcher has to be rebuilt
(`guard_build.sh`) and the first session should start wheels-up.
