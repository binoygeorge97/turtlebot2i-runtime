# A model of the robot learned from its drive logs

The aim is a "digital twin": a model that, given the commands, says what the
robot will do, well enough that a controller can be trained through it
(differentiable predictive control, DPC) instead of on the robot. This page
covers the first step, identifying the robot from logged data.

Everything is in discrete time. One step is one packet from the base, 20 ms.

```
u[k] = (v_cmd, w_cmd)   what the controller hands to the wheel corrections
y[k] = (v, w)           what the robot did: forward speed from the encoders,
                        turn rate from the gyro heading
model:  y[k+1] = f(commands and answers up to step k)
pose:   heading += w * 20 ms,   position += v * 20 ms along the heading
```

The wheel corrections (`drive_corrector`) are inside the model on purpose: a
controller trained through it will sit where LQR and MPC sit now, above them.

## The code

| File | What it does |
|---|---|
| `python/twin/drive_logs.py` | reads the drive program's `--log` files into runs of `u` and `y` |
| `python/twin/fitted_model.py` | the simple model: per channel a dead time, then a first-order lag, fitted by simulation error |
| `python/twin/gru_model.py` | a small recurrent network (GRU, PyTorch), trained to run by itself for 3 s at a time |
| `python/twin/evaluate.py` | scores any model on held-back runs: pose error 1, 2 and 6 s ahead |
| `python/twin/identify.py` | fits, trains, scores and draws the picture below |
| `python/twin/selftest.py` | checks the fitting code on a made-up robot whose answer is known |
| `extras/ident/ident_drive.py` | plays varied commands to `kobuki_drive`, for the data that is missing |
| `extras/ident/ident_sim.sh` | those drives, and what stops them, on the simulated robot |

```bash
python3 python/twin/selftest.py --gru
python3 python/twin/identify.py --logs <folder with the logs> --index runs_index.csv \
    --test 4,M4,M5 --val A --exclude 1,M1 --out twin_out
```

`--logs` and `--index` may be given several times, once per folder of logs.

`drive_logs.py`, `fitted_model.py` and `evaluate.py` need numpy only;
`--no-gru` fits and scores without PyTorch.

### How a model is scored

Not by its next-step prediction, which flatters every model. At many moments
of a held-back run the model is shown the last second of commands and
answers, then only the commands for the next 6 s, and has to say what the
robot does. Its speeds are added up to a pose and compared with the pose the
log's own speeds add up to, 1, 2 and 6 s ahead (6 s is as far as MPC plans).
The same is done for the one window per run that starts at rest, and for the
whole run from its first command.

The networks are trained the same way: 0.5 s of warm-up on logged data, then
3 s on their own answers, with the error taken over all of it.

## First fit: the 14 runs of 2026-12-27

Twelve floor runs (7.4 minutes, LQR and MPC paths, every step exactly 20 ms).
Fitted to eight, stopped by one, tested on three that were never fitted to:
LQR run 4, MPC runs 4 and 5. The two wheels-up runs are left out.

RMS error of the predicted pose on the held-back runs:

| Model | 1 s ahead | 2 s ahead | 6 s ahead |
|---|---|---|---|
| Kinematics only (does as told, at once) | 0.8 mm, 0.32 deg | 0.9 mm, 0.54 deg | 2.6 mm, 1.00 deg |
| Fitted delay + lag | 0.4 mm, 0.18 deg | 0.6 mm, 0.30 deg | 1.8 mm, 0.66 deg |
| GRU, 32 units (three seeds) | 0.3 mm, 0.16 to 0.17 deg | 0.4 mm, 0.25 to 0.27 deg | 1.4 to 1.6 mm, 0.55 to 0.76 deg |
| Fitted + GRU correction (three seeds) | 0.4 mm, 0.18 deg | 0.5 mm, 0.28 deg | 1.5 mm, 0.61 to 0.62 deg |

![One held-back run against the models, and the scores](twin_first_fit.png)

What this says:

- **The network matches the fitted model and does not beat it.** Six seconds
  ahead both are within about 2 mm and 0.7 degrees, and the spread between the
  network's seeds is as large as its lead. This is what the plan expected at
  this speed.
- **Setting off from rest is the one place the network is clearly better.**
  The wheels do nothing for 0.14 s and then pick up over half a second,
  which a lag cannot copy: the first second is 1.7 mm off for the network and
  3.6 mm for the fitted model. That rests on three starts only.
- **Turning is about 0.22 s late**: nothing for 0.08 s (4 steps), then a lag
  of 0.14 s. The MPC work found 0.08 s and 0.18 s. These logs cannot choose
  between the two: every pair from "no dead time, 0.22 s lag" to "0.14 s dead
  time, 0.06 s lag" fits within 1%, because the commands in them change
  smoothly. Forward speed follows with a lag of 0.17 s.
- **What is left is not model error the logs can show.** The gyro and the
  wheels disagree about the turn rate by up to 0.18 deg/s for a whole run
  (9.7 degrees over the 54 s of MPC run 3, 0.1 over LQR run C), and it
  differs from run to run. Over 6 s that is up to a degree, the size of every
  model's error. The gyro's offset was not the cause in the one run with a
  long rest after it (0.07 degrees of drift in 17 s). Without a measurement
  from outside the robot, nothing here can tell which sensor is right.
- **Whole runs, 40 to 54 s on commands alone**, end 2 to 85 mm and up to 4.7
  degrees from the log, with no model ahead. A controller closes that loop.

### What these logs cannot support

- **One forward speed.** Every run was commanded at 0.0375 m/s. The fit says
  so itself: a gain cannot be told from an offset (`commands_vary`), and
  asked what the robot does at 0.05 m/s the three network seeds answer 48.4
  to 49.1 mm/s. That is a guess; nothing in the data backs or refutes it.
- **Smooth turn commands only**, within 6.2 deg/s, so the dead time and the
  lag cannot be separated (above), and nothing is known about turning on the
  spot or a turn with a speed change.
- **One carpet, one battery state** (15.5 to 15.8 V), about a dozen starts from rest.

A controller trained through a model finds the model's mistakes and uses
them. So the varied drives came before any DPC; the next section has them.

## Second fit: with the identification drives of 2026-12-29

Eleven drives of varied commands were played on the lab carpet (below), 6.4
minutes on the floor in 15 runs, every one to its end with no fault or stop
and every step 20 ms. Fitted to the eight runs used before plus twelve of
the new ones (20 runs, 8.7 minutes), stopped by LQR run A and one random
drive, and tested on runs never fitted to: the two random drives held back
for this (`Trand5`, `Trand6`) and the three from the first fit.

```bash
python3 python/twin/identify.py --logs <logs of 12-27> --index runs_index.csv \
    --logs <logs of 12-29> --index twin_runs_index.csv \
    --test Trand5,Trand6,4,M4,M5 --val A,Trand4 --exclude 1,M1,T0 --out twin_out
```

RMS error of the predicted pose on the two held-back random drives (83 s,
forward speed 25 to 50 mm/s, turn rate up to 6.2 deg/s, changing every 0.3
to 2 s):

| Model | 1 s ahead | 2 s ahead | 6 s ahead |
|---|---|---|---|
| Kinematics only | 1.1 mm, 0.84 deg | 1.5 mm, 1.12 deg | 3.4 mm, 1.10 deg |
| Fitted lag | 0.5 mm, 0.26 deg | 0.7 mm, 0.38 deg | 1.7 mm, 0.44 deg |
| GRU, 32 units (three seeds) | 0.4 to 0.5 mm, 0.23 to 0.25 deg | 0.7 to 0.8 mm, 0.25 to 0.31 deg | 1.7 to 2.1 mm, 0.46 to 0.74 deg |
| Fitted + GRU correction (three seeds) | 0.4 to 0.5 mm, 0.24 to 0.25 deg | 0.6 to 0.7 mm, 0.29 deg | 1.5 to 1.8 mm, 0.41 to 0.63 deg |

The same drives, predicted by the models of the first fit, which had seen one
speed and smooth turns only:

| Model, fitted to the 12-27 runs only | 1 s ahead | 2 s ahead | 6 s ahead |
|---|---|---|---|
| Fitted delay + lag | 0.5 mm, 0.33 deg | 0.7 mm, 0.48 deg | 1.8 mm, 0.60 deg |
| GRU (three seeds) | 0.5 to 0.6 mm, 0.31 to 0.35 deg | 0.8 to 0.9 mm, 0.44 to 0.46 deg | 2.2 to 2.5 mm, 0.92 to 1.09 deg |
| Fitted + GRU correction (three seeds) | 0.5 to 0.6 mm, 0.30 to 0.31 deg | 0.7 to 0.8 mm, 0.40 to 0.44 deg | 1.6 to 2.1 mm, 0.48 to 0.69 deg |

![A held-back random drive against the models, and the scores](twin_robot_fit.png)

What this says:

- **The varied drives mattered most for the network.** Trained on the old
  runs alone, the plain network was worse than the fitted model on the random
  drives (about 1.0 against 0.6 degrees, 6 s ahead). With the new drives its
  heading error roughly halves. On the old path-following runs it stays
  about where it was (1.7 mm and 0.7 degrees 6 s ahead, against 1.4 to 1.6
  mm and 0.55 to 0.76 degrees).
- **The network still does not beat the fitted lag, 6 s ahead.** All three
  model kinds end within about 2 mm and 0.4 to 0.7 degrees, and the spread
  between seeds is as large as any lead. One and two seconds ahead the
  networks are a little better in heading (0.3 against 0.4 degrees at 2 s).
- **Setting off from rest is still where a network helps.** In all 14 new
  starts the wheels did nothing for exactly 7 steps (0.14 s), then picked
  up. Over the five held-back starts the first second is 4.1 mm off for the
  fitted lag, 1.0 to 1.6 mm for the plain network and 0.4 to 2.9 mm for the
  correction network.
- **Dead time and lag can now be told apart, and there is no dead time to
  see.** Turn rate follows the (ramped) command as a lag of 0.25 s, gain
  0.99; forward speed as a lag of 0.16 s, gain 1.01. A dead time of 0.08 s
  with a shorter lag, which fitted the old runs equally well, now fits 18%
  worse. The total lateness is the same as the MPC work found (0.08 + 0.18
  s); it is the split that differs. The 0.14 s at a start is something else:
  it happens only from rest.
- **The robot holds what it is asked.** On the steady stretches the forward
  speed was within 2.5% of the command at 25, 30, 37.5, 45 and 50 mm/s, and
  the turn rate on the spot within 4% at 12.5, 18.7 and 24.9 deg/s.
- **Whole drives on commands alone favour the simple model.** Over the 41 s
  of each random drive the fitted lag ends 2 and 17 mm and 1.1 and 1.3
  degrees from the log, about where kinematics alone ends. The networks end
  3 to 94 mm and 0.4 to 7.5 degrees off, different for every seed. They were
  trained on 3 s stretches and drift when left alone far longer.
- **The floor under all of them is the sensors.** Every model leaves about 1
  mm/s and 0.75 deg/s per step unexplained, the same for all. Gyro and
  wheels disagreed by 0.2 to 1.4 degrees over each 41 s random drive.

### What this fit still cannot support

- **A narrow envelope**: wheels between 0.025 and 0.05 m/s, forward only, up
  to 6.2 deg/s while driving and 25 deg/s on the spot. Nothing outside it.
- **Ramped commands.** `kobuki_drive` ramps each wheel while steering by
  request, so nothing here says how the robot answers a sharper step.
- **One session.** The held-back drives are from the same hour, carpet strip
  and battery (15.6 to 15.7 V) as the ones fitted to. They test new command
  sequences, not another day or floor.
- **No outside measurement.** Poses are the robot's own wheel and gyro
  estimates. Where the robot really ended was not taped.
- One base packet was lost in the standstill after the sweep; the loader
  drops the 11 rows after it. No packet was lost while driving.

For training a controller through the model, the correction network on top
of the fitted lag is the candidate: it starts as the fitted model, is never
clearly worse than it over the 6 s a controller plans, is better at starts,
and its seeds agree with each other at least as well as the plain network's. The
fitted lag alone is the check to keep beside it: a controller that only
works through the network has found the network's mistakes.

## The identification drives

`extras/ident/ident_drive.py` plays a planned sequence of commands to a
running `kobuki_drive` as `vel` requests, the same ones the keyboard driving
page sends. No C++ changed, and it cannot move the robot by itself: the
drive program applies every stop it has, the watcher, the wheel limits and
the motion budget, and stops by itself 0.3 s after the requests end.

```bash
python3 extras/ident/ident_drive.py list           # the drives and the floor each needs
python3 extras/ident/ident_drive.py plan turns     # one drive in words; moves nothing
python3 extras/ident/ident_drive.py run random --seed 3
B=build extras/ident/ident_sim.sh                  # all of them on the simulated robot
```

| Drive | What it varies | Lasts |
|---|---|---|
| `speeds` | forward speed in steps, 0.025 to 0.05 m/s, straight | 27 s |
| `turns` | turn rate in steps, left then right, at three speeds | 32 s |
| `sweep` | turn rate as a wave, from 0.1 to 1.5 swings a second | 39 s |
| `random --seed N` | each wheel's speed drawn again every 0.3 to 2 s | 40 s |
| `spins` | on the spot, 12.5 to 25 deg/s | 20 s |
| `starts` | setting off and stopping five times, each different | 25 s |

Each wheel stays between the slowest speed it holds (0.025 m/s) and the
drive program's `--speed` (0.05 m/s), which is all the robot is allowed. By
plain geometry a drive stays within 1.8 m ahead, 0.20 m to either side and
20 degrees of its starting direction. The commands are played without
feedback, so the real robot drifts: on the simulated floor robot the drives
ended up to 9 degrees off the plan.

One limit to know: `kobuki_drive` ramps each wheel while steering by request
(0.10 m/s² up, 0.25 down), so a step of 25 mm/s arrives as a ramp of a
quarter of a second. The log records the ramped command, so the fit is
honest, but the steps are softer than a controller's could be. If the dead
time and the lag still cannot be separated after these drives, the next step
is a move in the drive program that plays a sequence without the ramp.

On the simulated robot (2026-12-28) all six drives ran to their end, and an
obstacle, a silent watcher, a bumper press, the motion budget and a killed
script each ended one at once.

On the robot (2026-12-29): `speeds` with the wheels up, then on the carpet
`spins`, `speeds`, `turns`, `sweep`, `starts` and `random` with seeds 1 to
6, each from the same start after a look through the camera. All ran to
their end; the obstacle watcher read clear on every line and no stop, fault
or refusal occurred. `drive_recorder` ran beside every drive (camera frames
for a later map) and cost the drive loop nothing: no frame late, no base
sample missed, every step 20 ms. The random drives ended within 5 cm and 3
degrees of their plain-geometry plans.

## Next

1. Train a controller through the model (differentiable predictive control)
   and compare it with LQR and MPC on the three paths already driven, in
   simulation first.
2. The S4 comparison from the plan, if wanted for the ablation: on this data
   it would land on the same floor as the other models.
3. If sharper commands are needed: a move in the drive program that plays a
   sequence without the wheel ramp, and a tape measurement of where the
   robot ends, to settle gyro against wheels.
