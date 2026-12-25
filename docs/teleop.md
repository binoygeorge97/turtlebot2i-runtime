# Driving from the keyboard

Steer the robot by hand from the laptop's keyboard, in a web page that also
shows the camera. It exists so that a person's steering can be recorded as
training data: the recorder (docs/recording.md) saves the commanded speed and
turn rate with every picture, and those are only worth learning from if a
person chose them.

```
     on the laptop                              on the NUC
┌──────────────────────┐          ┌──────────────────────────────────────────────┐
│ web browser          │  keys    │ teleop_server ──"vel V W"──▶ kobuki_drive ──▶ wheels
│ teleop/teleop.js     │ ───────▶ │ (passes on,      UDP on      (decides: every │
│ W A D, Space, Esc    │  status  │  cannot move     127.0.0.1    stop it has    │
│                      │ ◀─────── │  the robot)                   still applies) │
│                      │  picture │                                              │
│                      │ ◀─────── │ viewer_bridge (camera picture, as before)    │
└──────────────────────┘          └──────────────────────────────────────────────┘
```

## Keys

| Key | Does |
|---|---|
| `Enter` | Switch driving on or off. It is off when the page opens |
| `W` or `↑`, held | Forward at 5 cm/s |
| `A` / `D` or `←` / `→`, held | Turn on the spot, 20 degrees a second |
| `W` with `A` or `D` | Forward in a curve: 3.8 cm/s, 6 degrees a second |
| let go | Slow to a stop (about a fifth of a second) |
| `Space` | Stop now. Keys still held do nothing until they are let go |
| `Esc` | Stop and lock the robot. It stays locked until `drive.sh release` |
| `S` or `↓` | Nothing. There is no reverse: nothing on the robot looks backwards |

The speeds are settings of the teleop server (`--speed`, `--spin-speed`,
`--arc-inner`). The drive program scales down anything above its own
`--speed`, so the page cannot make the robot faster than it was started with.

## Try it without the robot

```bash
cmake -S . -B build && cmake --build build -j
B=build bash extras/astra_drive/manual_sim.sh    # every stop and lock, no browser needed
bash extras/teleop/page_sim.sh                   # the page itself, in a headless browser
```

The first needs only Python and also runs on the NUC. The second needs Node
with Playwright, so it is for a development machine.

To play with the page by hand against the pretend robot:

```bash
./build/fake_kobuki --quiet &                    # prints the pseudo terminal, e.g. /dev/pts/3
python3 extras/astra_drive/fake_watcher.py 47800 &
./build/kobuki_drive --port /dev/pts/3 --on-floor --clear-port 47800 --budget-s 600 &
./build/teleop_server --www teleop               # prints the address to open, with the key in it
```

## Use it on the robot

1. Start the watcher and the drive program as usual, and release the robot
   (`drive.sh start`, then `drive.sh release` on the operator's word).
2. Start the viewer bridge if the page should show the camera
   (`./build/viewer_bridge --www viewer --cpu 0`).
3. Start the teleop server: `extras/teleop/teleop.sh start`. It prints two
   lines to use on the laptop, like:

   ```
   ssh -L 8090:localhost:8090 -L 8080:localhost:8080 <user>@<robot>
   then open:  http://localhost:8090/#3f9a1c0b77de
   ```

4. On the laptop, run the `ssh` line in a terminal (PowerShell has `ssh`
   built in) and leave it open. Then open the address in a browser.
5. Press `Enter` in the page and hold `W`.

To record the drive, start `drive_recorder` as well, in any order. Nothing
else changes: frames recorded while a person steers have `move_kind` 3, and
their command columns are the person's own steering (see below).

**Motion time.** The drive program allows a fixed amount of motion per start
(`--budget-s`, 60 s in `drive.sh`, 600 s at most). Steering by hand uses it up
quickly. The page shows what is left and says so when it is gone; the drive
program then has to be restarted. Raising `BUDGET_S` in `drive.sh` is the
operator's decision.

## Who can drive

The viewer page can only watch, and that has not changed: the viewer bridge
still throws away everything a browser sends. Driving goes through a second,
separate program, and that one is guarded:

- **By default it listens on the NUC itself only** (127.0.0.1). The laptop
  reaches it through the SSH tunnel in step 4, so only someone who can log in
  to the robot can drive, and what the keyboard sends is encrypted on the way.
- **`LAN=1 teleop.sh start`** (`--lan`) opens it to the whole network
  instead, with no tunnel: open `http://<robot's address>:8090/#<key>`. Then
  anyone on the same network who has the key can drive, and the key crosses
  the network unencrypted.
- **Either way the page needs the key.** A new random key is made every time
  the server starts. It is in the address the server prints, after the `#`.
- **A page from any other web site cannot connect**, even in the same
  browser: the server refuses WebSockets that its own page did not open.
- **One driver at a time.** A second page with the key can watch the status
  and can stop and lock the robot, but its keys do nothing until the first
  page has gone.

What the page can never do: release the robot, clear a safety stop, raise a
speed or the motion time, or drive backwards. It can only make the robot
safer than the terminal left it (stop, lock).

## What stops the robot

Steering by hand is a second way to drive beside the moves, inside the same
drive program, so **every stop the drive program already has applies
unchanged**: bumper, cliff, a lifted wheel, the charger plugged in, motor
over-current, a stalled or runaway wheel, no packets from the base, the stop
file, the lock, the motion budget, and the guard process that stops the
wheels if the program is killed. The ones that lock a move also lock hand
steering until `drive.sh release`.

For the obstacle watcher the rule is the one the moves have: **any forward
speed needs the watcher to say clear** (ahead and on both sides), and stops
at once when it does not or goes silent. Turning on the spot does not need
it, so the robot can always be turned away from what blocks it. The camera
only looks forward, so nothing checks what a turn on the spot swings towards
except the bumper.

On top of those, because a person and a network are now in the loop:

| What happens | What the robot does | Where |
|---|---|---|
| The key is let go | Slows to a stop in about 0.2 s | page sends zero at once |
| The window loses the keyboard (another window clicked, tab hidden) | Stops, driving switched off | page |
| The page or the browser is closed | Stops at once | teleop server sees the connection end |
| The laptop freezes, Wi-Fi drops, the SSH tunnel dies | **Stops within 300 ms**, without any message arriving | drive program |
| The teleop server crashes or hangs | Stops within 300 ms | drive program |
| Messages held back by Wi-Fi arrive late, in a rush | Thrown away if more than 200 ms old | teleop server |
| `Space`, the Stop button, or `drive.sh stop` | Stops at once. A key still held does not start it again | drive program |
| `Esc` or "Stop and lock" | Stops and locks (creates the stop file) | teleop server, drive program |

The 300 ms rule is the one everything else rests on. A request from the page
is good for 300 ms only, so the page repeats it 20 times a second while a key
is held; whatever breaks between the keyboard and the drive program, the
requests stop arriving and the robot stops. At 5 cm/s that is 1.5 cm.

If the watcher blocks the way while `W` is held and then clears, the robot
drives on without `W` being pressed again: a held key is a standing request.
After a safety stop that locks, it does not.

## What gets recorded

While a person steers, the drive program publishes `move_kind` 3, and as the
commanded speed (`v_target_m_s`, `w_target_rad_s`; in a recording
`v_cmd_m_s`, `w_cmd_rad_s`) **the person's command after the limits and the
ramps**. Keys are on or off, but each wheel's speed changes at a limited
rate (0.10 m/s² up, 0.25 m/s² down), so the recorded command moves smoothly
between the values in the table above. That makes it a continuous label, not
five fixed ones.

One thing is deliberately left out of the label. Driving straight, the drive
program holds the heading with the gyro, as it does on a straight move,
because this robot otherwise creeps left by about 3 degrees a metre. That
small correction is sent to the wheels but not published as the command, so
the label says "straight" when the person asked for straight.
`kobuki_drive --log` has both: `w_asked_deg_s` and `w_target_deg_s`.

When the watcher or a safety stop overrides the person, the command drops to
zero while the key may still be down. Those frames are easy to find in a
recording: `watcher_clear` is 0, or `faulted` is 1.

## How it is built

| Path | What |
|---|---|
| `src/control/manual_drive.*` | Requests to wheel speeds: time limit, no reverse, wheel limit, ramps, heading hold. Pure, unit tested |
| `tools/kobuki_drive.cpp` | The `vel V W` request and its place beside the moves |
| `src/teleop/teleop_protocol.hpp` | Page messages, keys to speeds, late-message filter. Pure, unit tested |
| `tools/teleop_server.cpp` | The program on the NUC: key, one driver, passing requests on |
| `teleop/` | The page: `index.html`, `teleop.js`, `style.css` |
| `src/telemetry/web_server.*` | Gained text messages from the page, loopback-only listening and the same-site check. All off unless asked for, so the viewer bridge is unchanged |
| `extras/teleop/teleop.sh` | Start and stop the server on the robot |
| `extras/astra_drive/manual_sim.sh`, `hold_vel.py` | Simulated runs of every stop and lock |
| `extras/teleop/page_sim.sh`, `page_test.js` | The page in a headless browser against the pretend robot |

The teleop server is a separate program from the viewer bridge for two
reasons. The bridge compresses pictures and builds the map in the same loop
that would have to pass keys on, so keys would wait behind a picture. And the
program that can make the robot move should be small enough to read in one
sitting and be absent whenever nobody is driving.

## Checked so far, and not

In simulation (the pretend base with the real floor's faults, a pretend
watcher): 10 s of `W` ends 0.50 m ahead and 0.2 degrees off; every stop in
the tables above happens; the page's keys, focus loss, closing, a frozen
server, the key check, the second driver and a foreign page behave as
described; and the moves are unchanged (the nine-step path ends at the same
millimetre as before).

**None of this has run on the real robot.** Two things to expect there: the
real wheels start turning at a different speed than the model's, so a very
short tap on `A` or `D` may do more or less than in simulation; and over
Wi-Fi some messages will be late, which shows as "late" and "dropped" in the
page's Link line. The first real session should start wheels-up.
