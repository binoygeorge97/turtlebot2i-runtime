# Astra obstacle watcher and step-drive helpers

These files are **not part of the runtime** and are not built by CMake. They
depend on Orbbec's OpenNI SDK (not included, not redistributed here) and on a
fixed layout on the robot's computer: the scripts expect themselves in
`~/tools`, the SDK unpacked under `~/orbbec-openni`, and the runtime built in
`~/turtlebot2i-runtime-wip/build`.

The only link to the runtime is a 12-byte UDP message on 127.0.0.1:47800
(`ClearanceMessage` in `tools/kobuki_wheel_test.cpp`). Any other depth source
could send the same message.

| File | What it does |
|---|---|
| `astra_guard.cpp` | Obstacle watcher. Fits the floor from the depth image, watches a strip 0.5 m wide ahead, and says clear or not clear 30 times a second. Not clear also covers a blanked view, stale frames and a moved camera. |
| `guard_build.sh`, `guard_try.sh` | Build the watcher against the SDK, and run it briefly. |
| `astra_capture.cpp`, `astra_run.sh` | Grab depth and colour frames to check the camera. |
| `astra_png.py`, `astra_floor.py`, `side_gap.py` | Turn a snapshot into a picture, analyse the floor fit, and print the room on each side of the path. Python standard library only. |
| `drive.sh` | One bounded move at a time: `start`, `look`, `fwd CM`, `left DEG`, `right DEG`, `status`, `release`, `lock`, `end`. Moves need the watcher clear, no stop file, and an explicit release since boot. 60 s motion budget per start. |
| `fake_watcher.py`, `step_sim.sh`, `closed_loop_sim.sh` | Tests of the move tool against `fake_kobuki`, with no robot and no camera. |

Known limits found on the floor: turns below about 8 degrees do nothing, a
10 degree turn gives about 9, straight steps creep left by up to a degree, and
the watcher does not check the sides.
