# Recording drives for training

`drive_recorder` saves a drive to disk: the camera's pictures and depth, the
wheel and gyro data, and the speed commands that were sent, all stamped on
one clock. The recordings are the training data for a network that looks at
a picture and outputs forward speed and turn rate, by copying how the robot
was driven (behaviour cloning).

```
            on the NUC
┌──────────────────────────────────────────────────────────────┐
│ drive program ──▶ /tb_base_log  last 20 s of control ticks ─┐ │
│ (real-time)                                                 ├─▶ drive_recorder ──▶ recordings/<name>/
│ Astra watcher ──▶ /tb_colour    newest picture ─────────────┤ │  (low priority)
│                   /tb_depth     newest depth image ─────────┘ │
└──────────────────────────────────────────────────────────────┘
```

Like the viewer bridge, the recorder is a spectator: a separate, low-priority
process that maps the shared memory read-only. It can start, stop or crash
without the drive program or the obstacle watcher noticing, and it runs
alongside the viewer.

## Try it without the robot

```bash
cmake -S . -B build && cmake --build build -j
bash extras/recording/record_sim.sh        # records the pretend robot for 10 s and checks the result
```

## Use it on the robot

Start it next to the drive program (`kobuki_drive`) and the Astra watcher
(`astra_guard`), in any order. It waits for whichever is not running yet.

```bash
./build/drive_recorder --out ~/recordings                 # until Ctrl-C
./build/drive_recorder --out ~/recordings --seconds 60
python3 python/check_recording.py ~/recordings/<name>     # is anything missing?
```

The check needs nothing but Python, so it runs on the NUC as it is.

It prints a line every 5 seconds and a summary at the end:

```
     5 s  frames 51 (late 0)  base 250 (missed 0)  1.79 MB/s  cpu 6% of one core  jpeg 4.3 ms
saved /home/turtlebot/recordings/20261224_215500
  10.0 s, 17.7 MB, reached --seconds
  camera frames 101, late 0, longest gap 109 ms, jpeg 4.4 ms mean / 5.9 ms worst
  base samples 500, missed 0
```

`late` and `missed` should stay 0. The numbers above are from a development
machine. On the NUC, with the robot standing still and the drive program,
the watcher and the viewer all running, the first recordings measured:

| | |
|---|---|
| Recorder's processor use | 26 to 40% of one core |
| Compressing one picture | 25 to 38 ms on average, 46 ms at worst |
| Frames late, control ticks missed | 0 and 0 |
| Disk | 2.35 MB/s, about 8.5 GB an hour (real pictures compress less well than the simulator's) |
| Drive program's tick timing, watcher's frame rate | unchanged |

The drive program must be a build that includes `/tb_base_log` (this change
adds it), so rebuild and restart it once. With an older one still running
the recorder says so and falls back to watching the newest sample, which can
miss ticks.

| Option | Default | Meaning |
|---|---|---|
| `--out DIR` | `recordings` | Where recordings go, one folder each |
| `--name NAME` | date and time | The folder's name. An existing folder is never written over |
| `--fps N` | 10 | Camera frames per second to keep, of the camera's 30. `0` keeps every frame |
| `--jpeg-quality N` | 85 | 1 to 100 |
| `--depth half\|full\|off` | `half` | 320x240 (every second pixel), 640x480, or no depth |
| `--seconds N` | until stopped | Stop by itself after N seconds |
| `--min-free-gb N` | 2 | Refuse to start, or stop cleanly, when the disk has less than this left |
| `--cpu N` | not pinned | Keep the recorder on one core. Leave it out unless a core is known to be idle: the watcher is not pinned and uses most of a core, and a recorder pinned to the same one has to wait for it. Never core 1, which the control thread uses |
| `--prefix NAME` | `tb` | Read `/NAME_base_log` etc. instead; matches `telemetry_sim` |

Disk use at the defaults is about 2.4 MB/s on the robot, or 8.5 GB an hour:
roughly 0.8 MB/s of pictures and 1.5 MB/s of depth. `--depth off` leaves
about 3 GB an hour.

## What a recording contains

```
recordings/20261224_215500/
├── meta.json      settings, camera geometry, counts, how the recording ended
├── base.csv       one row per control tick (50 Hz)
├── frames.csv     one row per recorded camera frame
├── colour.mjpeg   the pictures, one JPEG after another
└── depth.u16      the depth images, raw little-endian uint16 millimetres (0 = no reading)
```

**frames.csv** is what training reads. Each row has:

| Columns | Meaning |
|---|---|
| `stamp_ns` | When the camera process got the picture (CLOCK_MONOTONIC, nanoseconds) |
| `jpeg_offset`, `jpeg_bytes` | Where the picture is in `colour.mjpeg` |
| `depth_index`, `depth_stamp_ns` | Which image in `depth.u16` goes with it (-1 = none) and when that was taken |
| `v_cmd_m_s`, `w_cmd_rad_s` | **The label**: forward speed and turn rate (left positive) being sent to the base at that moment |
| `v_meas_m_s`, `w_meas_rad_s` | What the wheels were really doing |
| `x_m`, `y_m`, `heading_rad` | Where the robot thought it was (drifts) |
| `move_id`, `move_kind`, `move_phase` | What the drive program was doing: kind 0 none, 1 forward, 2 turn, 3 steered by hand |
| `watcher_clear`, `nearest_mm`, `left_mm`, `right_mm` | What the obstacle watcher saw ahead and to each side |
| `base_stamp_ns`, `base_tick` | Which row of `base.csv` the base columns were copied from |

**base.csv** has the same base columns for every tick, plus the sensors
(bumper, cliff, wheel drop, battery, faults). Use it when a frame's own row
is not enough: the command 200 ms after a picture, the speeds over the last
second, and so on. Frames and ticks share one clock, so they line up exactly.

**The command columns** are `BaseSample::v_target_m_s` and `w_target_rad_s`:
what the control tick sent to the wheels after its limits and ramps, not the
raw request. While a person steers (`move_kind` 3) they are the person's
command after the limits and ramps, without the small heading correction
the drive program adds on straights (docs/teleop.md).

A recorder that is killed leaves a usable recording: rows are flushed once a
second, and `meta.json` says `"complete": false`.

## How nothing goes missing unnoticed

- **Control ticks.** A shared-memory topic that holds only the newest value
  loses one whenever two are published close together or the reader looks a
  moment late. So the drive program also keeps its last 1024 samples (20 s)
  in `/tb_base_log` (`src/telemetry/shm_history.hpp`), and the recorder reads
  everything since its last look. The cost on the control thread is one more
  200-byte copy per tick, with no system call. `missed` in the summary counts
  any tick that still got away.
- **Camera frames.** The recorder keeps 10 of the camera's 30 frames a
  second, which leaves time to compress each one. `late` counts recorded
  frames that came more than 1.5 periods after the one before. A late frame
  is still labelled correctly, because it keeps the camera process's own
  timestamp.
- **Disk.** Rows are appended and flushed every second. The recorder stops
  cleanly when the disk runs low or a write fails.

## Limits to know about

- `stamp_ns` is when the watcher received the frame, not when the shutter
  opened. The Astra's own delay (some tens of milliseconds) is not measured.
- Colour and depth come from two sensors and are not taken at the same
  instant; `depth_stamp_ns` says how far apart each pair is.
- Half-size depth takes every second pixel. Its focal length in `meta.json`
  is halved to match.
- The labels are whatever drove the robot. Frames with `move_kind` 1 or 2
  come from the drive program carrying out fixed moves ("forward 60 cm",
  "turn 30 degrees"); a network trained on those learns the moves and nothing
  about choosing a path. Frames with `move_kind` 3 were steered by a person
  from the keyboard (docs/teleop.md), and are the ones to train on. Keep
  only those, for example `frames["move_kind"] == 3`.

## Reading a recording in Python

`python/tb_recording.py` needs only numpy and Pillow (or OpenCV), which
Kaggle and Colab already have.

```python
from tb_recording import Recording

rec = Recording("recordings/20261224_215500")
print(rec)                       # frames, duration, complete or not
image = rec.colour(0)            # uint8, 480 x 640 x 3, RGB
depth = rec.depth(0)             # uint16 mm, 240 x 320, or None
v, w = rec.commands()[0]         # the label for frame 0
ahead = rec.commands_at(rec.frames["stamp_ns"] + 200_000_000)   # 200 ms later

dataset = rec.torch_dataset(size=(160, 120))   # (picture, command) pairs for PyTorch
```

Check a recording:

```bash
python3 python/check_recording.py ~/recordings/20261224_215500   # needs only Python: use this on the robot
python3 python/tb_recording.py ~/recordings/20261224_215500      # also decodes every picture; needs numpy and Pillow
```

Both look for missing ticks, late frames and pictures that are not whole,
and end with `OK: nothing missing` or a list of problems. Add
`--save-frame 10 frame10.jpg` to the first one to pull out a single picture
and look at it.

## Getting recordings to Kaggle

```bash
# on the laptop: copy from the NUC, then zip
scp -r turtlebot:recordings/20261224_215500 .
```

Upload the folder (zipped or not) as a private Kaggle dataset, add
`python/tb_recording.py` to the notebook, and open it with
`Recording("/kaggle/input/<dataset>/20261224_215500")`.
