# A controller trained through the model of the robot (DPC)

LQR and MPC work out a turn rate from a model that is two lines of algebra.
The networks in `models/` copy what they answer. This page is about the
third way: a network that copies nothing. It is trained by driving the
models of the robot that were fitted to the robot's own logs
([twin.md](twin.md)), with MPC's cost and limits charged on every drive.
That is differentiable predictive control (DPC, [Drgoňa et al.
2020](https://arxiv.org/abs/2011.03699)).

Everything is in discrete time. One step is one packet from the base, 20 ms.

**Where it stands (2026-12-30): trained and driven in simulation only. It
has not driven the robot.**

- `models/path_policy_dpc.txt` is a controller trained this way. The drive
  program takes it with `follow nn dpc [SWING_DEG]`.
- **It keeps the swing limit on a robot that turns late, without being told
  the lag.** On the 2 m line started 10 cm to the side, on the twin's fitted
  lag: 14.8 degrees for a limit of 15 and 8.0 for 8. MPC as first driven goes
  to 15.5 and 8.5; MPC told of the lag keeps 15.0 and 8.0.
- **It is more careful than MPC with a swing limit, and so a little later
  and dearer**: within 1 cm of the line after 42.0 cm against MPC's 40.4 to
  40.9 (limit 15), 69.7 cm against 67.1 to 67.5 (limit 8), at 0.5 to 3%
  more of MPC's cost. Without a swing limit the two cost the same.
- **It holds on models it was not trained through**: twins that are a
  network alone (largest swing 14.9 to 15.3 and 8.0 to 8.5), and the drive
  program's simulated floor robot (14.7 and 7.8).
- **The twin is what teaches it the lag.** The same training on a robot that
  does as it is told at once gives a controller that goes 2 to 3 degrees
  past the limit on the lagging twins.
- **A memory helps, the measured turn rate does not.** A recurrent
  controller is half as far behind MPC; it is Python only so far.

## The idea in one loop

MPC solves a small optimisation on every packet: "from where the robot is
now, which 30 turn rates make the next 6 s cheapest?" DPC asks the same
question once, beforehand, about a *controller*: "which network, used at
every step, makes drives from everywhere cheapest?"

```
x[k]   = (e_y, e_th)             sideways and heading error, as the follower measures them
u[k]   = clip(network(x[k], the path's bends ahead, swing limit, ...))    turn rate / limit
y[k+1] = twin(u[0..k])           what the robot does with it: forward speed, turn rate
x[k+1] = geometry(x[k], y[k+1])  where that takes it on the path

price  = sum over 300 steps of (q_y e_y^2 + q_th e_th^2 + r u^2) * 20 ms      MPC's cost
       + LQR's cost-to-go from where the drive ends                           MPC's "rest"
       + a charge for every step the nose is past the swing limit
```

Every line is differentiable, the twin included (it is a lag or a small
recurrent network). So the price of a whole drive can be traced back,
through 300 steps of robot and geometry, to each weight of the network, and
the weights moved a little downhill. Do that for a few thousand batches of
drives and the network is a controller. Nothing ever asks LQR or MPC what
they would do.

What that buys, and what it does not:

| | MPC | copy of MPC | DPC |
|---|---|---|---|
| Work per packet on the robot | a plan: 0.8 ms on the Celeron | one pass: 30 us | one pass of a network of the same size (not timed on the robot yet) |
| Model of the robot it uses | kinematics, optionally a lag it is told | whatever MPC used | anything that can be differentiated: here the twins |
| Turn rate limit | in the plan | clipped | clipped |
| Swing limit | in the plan: kept, on the model it plans with | as well as it copies | charged in training: kept as well as training got it |
| Needs a solver | yes | to make the training data | no |
| A new path or weight | nothing to do | train again | train again |

## What the network is given, and where it sits

The same place in `PathFollower::update()` as the copies, under the same
checks (`src/control/path_policy.hpp`): its answer is clipped to the turn
rate there is, it steers only with the speed, weights and swing limit it was
trained for, and outside the range it was trained on (30 cm, 60 degrees) the
LQR law steers that packet. Every stop of the drive program is unchanged.

Its inputs are the copies' eleven: the two errors, the path's curvature
here and over MPC's 6 s, the swing limit. `models/path_policy_dpc.txt` has
exactly those.

The file and the follower also take a twelfth, for a network trained with it:

```
11    how fast the heading error is changing  / 0.1 rad/s
```

measured as the follower already measures it for MPC's lag option (the gyro
heading's change over the last three packets, less what the path's own curve
needs). The reason to try it: the twins turn late, by a lag of 0.25 s, and
the two errors alone do not say whether the robot has just been told to turn
back or not. The rate does. **In simulation it turned out not to be needed**
([below](#does-it-need-the-turn-rate-or-a-memory)): the network with eleven
inputs keeps the swing limit on the lagging twins as well as the one with
twelve. It cannot see the turning that is still to come, but from the twin it
learns how much usually is still to come at each place, and starts back that
much earlier. MPC's lag option does the same by hand: it is told "0.26 s" and
shifts its two errors by that much turning. So the one with eleven inputs is
the one in `models/`, and the one with twelve is kept beside it in
`models/dpc_turn_rate/` because the robot, not the twin, has the last word.

```bash
./build/kobuki_drive ... --policy-dir models   # reads path_policy_dpc.txt with the copies
./build/kobuki_drive_cmd lqr 0.02 20           # the weights it was trained for
./build/kobuki_drive_cmd follow nn dpc 15      # it steers the paths that follow, swing held to 15
./build/kobuki_drive_cmd follow mpc 15         # back to MPC

./build/kobuki_drive ... --policy-dir models/dpc_turn_rate   # the one that is given the turn rate
```

`follow nn dpc` takes no lag: allowing for the lag is part of what it learned.

## How it is trained

`python/dpc/train_dpc.py`, on a laptop or desktop, never on the robot. On
every round:

1. **512 drives are drawn.** A path: straight, one arc, or up to three
   pieces joined (arcs down to the tightest the follower accepts). A place
   beside it: 2 mm to 30 cm off and 0.2 to 60 degrees off, at every size,
   because close to the path is where the robot spends its time. A swing
   limit, 5 to 40 degrees. A third of them set off from rest, the others are
   already moving and turning.
2. **The network drives each for 300 steps (6 s) on the robot model.** 6 s
   is as far as MPC plans, and what lies beyond is priced the way MPC prices
   it, with LQR's cost-to-go.
3. **The price is traced back and the weights are moved** (Adam, 3000
   rounds, the learning rate falling from 0.002 to 0.00002).

Four things in that are choices, and each is there for a reason:

- **Which robot model.** The default is the three correction networks on
  the fitted lag, side by side: a third of the drives on each. They agree
  with each other where the logs taught them and differ where they guessed,
  so a controller cannot lean on one network's guess. Trained through one
  model alone, a controller learns that model's mistakes; this is the risk
  [twin.md](twin.md) ends on.
- **What the models leave unexplained is added back in.** On the six random
  identification drives the turn rate differs from the fitted model by
  0.78 deg/s (rms), in a wobble that lasts a few packets, and the forward
  speed by 1.5 mm/s. The training robot wobbles like that (`plants.Wobble`),
  so that a controller is not trained on a robot that is quieter than the
  real one.
- **Every drive counts the same.** A drive that starts 30 cm off costs ten
  thousand times what one that starts 3 mm off costs, and would be all the
  training sees. So each drive's price is divided by what LQR would charge
  from its start.
- **The swing limit is a charge, not a promise.** Per degree past the
  limit, per second: 2 (and 2 times its square), on the scale where a whole
  drive costs about 1. MPC has the limit as a rule in its plan; a trained
  network can only be made to find going past it too dear. A robot that
  starts pointing further off than its limit is charged from where turning
  back nearly flat out gets it, as MPC's plan allows.

The turn rate limit needs none of this: the answer is clipped in training
exactly as it is on the robot.

## The code

| File | What it does |
|---|---|
| `python/dpc/settings.py` | the follower's numbers: speed, turn rate, weights, MPC's horizon |
| `python/dpc/lqr.py` | the LQR gain and cost-to-go, as the C++ works them out |
| `python/dpc/paths.py` | lines and arcs in batches, the robot's place on them, a network's inputs |
| `python/dpc/plants.py` | the twins as robots that can be stepped and differentiated; the wobble |
| `python/dpc/policies.py` | the controllers: feed-forward, recurrent, LQR; the policy file |
| `python/dpc/rollout.py` | one drive: controller, robot model, geometry, price |
| `python/dpc/train_dpc.py` | the training |
| `python/dpc/compare.py` | the driven paths with every controller on every model |
| `python/dpc/dpc_figure.py` | the picture below |
| `python/dpc/selftest.py` | checks the pieces against answers that are known |
| `src/control/path_policy.*` | reads `teacher dpc` and the twelfth input |
| `src/control/path_follower.cpp` | gives such a network the swing limit and, if it takes it, the rate |
| `tools/kobuki_drive.cpp` | `follow nn dpc [SWING_DEG]` |
| `tests/test_policy.cpp` | both networks in `models/` on the simulated floor robot |
| `extras/astra_drive/path_sim.sh dpc` | the whole drive program with it, on the simulated floor robot |

```bash
python3 python/dpc/selftest.py --train
python3 python/dpc/train_dpc.py --twin <twin fit folder> --out models/path_policy_dpc.txt
python3 python/dpc/compare.py --twin <twin fit folder> --out dpc_out --dpc "DPC=models/path_policy_dpc.txt"
B=build extras/astra_drive/path_sim.sh dpc
```

`<twin fit folder>` is what `python/twin/identify.py --out` wrote (the
project's files have the fit of 2026-12-29 as `twin/robot_fit`). Training
needs numpy and PyTorch and takes half an hour to an hour on a few cores
without a graphics card; the self-test with `--train` takes a minute and a
half. The robot needs neither. `models/path_policy_dpc.json` records what
the network in `models/` was trained with:

```bash
python3 python/dpc/train_dpc.py --twin <twin fit folder> --out models/path_policy_dpc.txt
python3 python/dpc/train_dpc.py --twin <twin fit folder> --policy mlp12 \
    --out models/dpc_turn_rate/path_policy_dpc.txt          # the one given the turn rate
python3 python/dpc/train_dpc.py --twin <twin fit folder> --policy gru --hidden 32 --iters 2000 \
    --out dpc_gru.pt                                        # the one with a memory (Python only)
```

## What came out

Eight controllers were trained (one seed each) and compared with
`compare.py` on the paths the robot drove on 2026-12-27, on every model of
the robot there is. Driving on a model a controller was *not* trained
through is the test that matters: [twin.md](twin.md) ends on the risk that a
controller learns its model's mistakes.

"DPC" below is `models/path_policy_dpc.txt`: eleven inputs, trained through
the three lag + network twins. "MPC" is its network copy, which was never
more than 0.4 mm from MPC itself.

![The controller trained through the twin beside MPC](dpc_compare.png)

The time plots are on a twin that is a network alone, which DPC was not
trained through. MPC as first driven plans with a robot that turns at once,
so it runs 0.4 degrees past the limit before it catches itself. MPC told of
the lag and DPC both come up to the limit and stop there. Then DPC lets the
nose come back about a second early (lower left). That second is the whole
of what it loses to MPC.

### The 2 m line started 10 cm to the side

Swing held to 15 degrees:

| Robot model driven on | Steered by | Largest swing | with wobble, worst of 8 | Within 1 cm after | Cost |
|---|---|---|---|---|---|
| as told (no lag) | MPC | 15.0 | 15.2 | 40.4 cm | 123.6 |
| as told (no lag) | MPC, told of the lag | 15.0 | 15.2 | 40.9 cm | 124.2 |
| as told (no lag) | DPC | 14.8 | 15.2 | 42.2 cm | 126.1 |
| fitted lag | MPC | 15.5 | 15.6 | 40.4 cm | 129.6 |
| fitted lag | MPC, told of the lag | 15.0 | 15.2 | 40.9 cm | 130.0 |
| fitted lag | DPC | 14.8 | 15.4 | 42.0 cm | 131.1 |
| lag + network (3 seeds) | MPC | 15.5 to 15.6 | 15.7 | 39.7 to 40.0 cm | 127.4 to 128.3 |
| lag + network (3 seeds) | MPC, told of the lag | 15.0 | 15.3 | 40.3 to 40.5 cm | 127.8 to 128.7 |
| lag + network (3 seeds) | DPC | 15.0 | 15.6 | 41.3 to 41.5 cm | 128.6 to 129.4 |
| network alone (3 seeds) | MPC | 15.4 to 15.6 | 15.8 | 39.8 to 40.1 cm | 128.1 to 130.1 |
| network alone (3 seeds) | MPC, told of the lag | 15.0 to 15.1 | 15.3 | 40.3 to 40.8 cm | 128.6 to 130.4 |
| network alone (3 seeds) | DPC | 14.9 to 15.3 | 15.8 | 41.4 to 42.0 cm | 129.4 to 131.0 |

Swing held to 8 degrees:

| Robot model driven on | Steered by | Largest swing | with wobble, worst of 8 | Within 1 cm after | Cost |
|---|---|---|---|---|---|
| as told (no lag) | MPC | 8.0 | 8.2 | 67.0 cm | 180.5 |
| as told (no lag) | MPC, told of the lag | 8.0 | 8.2 | 67.5 cm | 182.0 |
| as told (no lag) | DPC | 8.0 | 8.3 | 70.0 cm | 185.9 |
| fitted lag | MPC | 8.5 | 8.7 | 67.1 cm | 185.7 |
| fitted lag | MPC, told of the lag | 8.0 | 8.2 | 67.5 cm | 187.0 |
| fitted lag | DPC | 8.0 | 8.5 | 69.7 cm | 188.8 |
| lag + network (3 seeds) | MPC | 8.5 to 8.6 | 8.8 | 66.7 to 66.8 cm | 183.9 to 184.4 |
| lag + network (3 seeds) | MPC, told of the lag | 8.0 | 8.3 | 67.2 to 67.3 cm | 185.3 to 185.7 |
| lag + network (3 seeds) | DPC | 8.2 | 8.7 | 69.2 to 69.4 cm | 186.3 to 186.6 |
| network alone (3 seeds) | MPC | 8.4 to 8.6 | 8.8 | 66.6 to 67.0 cm | 184.4 to 186.1 |
| network alone (3 seeds) | MPC, told of the lag | 8.0 to 8.1 | 8.3 | 67.0 to 67.4 cm | 185.8 to 187.5 |
| network alone (3 seeds) | DPC | 8.0 to 8.5 | 8.9 | 69.0 to 70.2 cm | 187.2 to 190.5 |

"Cost" is MPC's own sum over the drive (errors and turning, no charge for
the swing). "With wobble" adds what the models leave unexplained to the
drive, eight times over; the worst of the eight is shown.

- DPC's largest swing is within 0.3 degrees of the limit on every model at
  15, and within 0.5 at 8. MPC as first driven is 0.4 to 0.6 past on every
  model that lags. MPC told of the lag is within 0.1.
- DPC is within 1 cm of the line 1 to 2 cm later than MPC at 15 and 2 to
  3.5 cm later at 8, and costs 0.5 to 3% more.
- With wobble all three go a few tenths further. DPC's worst is 0.9 past
  (8.9 for 8, on a network twin); MPC's is 0.8 as first driven and 0.3 told
  of the lag.

### No swing limit, and the curve

| Robot model driven on | Steered by | Largest swing | Within 1 cm after | Past the line | Cost |
|---|---|---|---|---|---|
| fitted lag | LQR | 26.5 | 30.3 cm | 1.2 mm | 118.4 |
| fitted lag | MPC | 26.1 | 30.6 cm | 1.4 mm | 118.3 |
| fitted lag | MPC, told of the lag | 24.8 | 31.6 cm | 1.7 mm | 118.2 |
| fitted lag | DPC | 24.8 | 31.8 cm | 1.2 mm | 118.3 |
| network alone (3 seeds) | LQR | 26.5 to 27.3 | 29.0 to 30.0 cm | 0.5 to 1.0 mm | 117.0 to 118.4 |
| network alone (3 seeds) | MPC | 26.1 to 26.9 | 29.3 to 30.2 cm | 0.6 to 1.1 mm | 116.9 to 118.3 |
| network alone (3 seeds) | MPC, told of the lag | 24.8 to 25.6 | 30.4 to 31.3 cm | 1.0 to 1.4 mm | 116.7 to 118.0 |
| network alone (3 seeds) | DPC | 24.9 to 25.7 | 30.3 to 31.4 cm | 0.3 to 0.9 mm | 116.7 to 118.1 |

With nothing to hold, all four cost the same within 0.2%. DPC drives like
MPC told of the lag: on the fitted lag 1.7 degrees less swing and 1.5 cm
later than LQR, for the same cost. On the curve (30 cm, 45 degrees of a 1 m arc,
30 cm) its largest sideways error is 0.3 mm on the fitted lag (LQR 0.4, MPC
0.3) and 0.7 to 1.0 mm on the network twins (LQR 0.8 to 1.3, MPC 0.7 to
1.2); with wobble all are about 1 mm.

### Which model it is trained through

Four controllers, all with twelve inputs, each trained through a different
model. Largest swing for a limit of 15 / of 8:

| Trained through | driven on: as told | fitted lag | lag + network (3 seeds) | network alone (3 seeds) |
|---|---|---|---|---|
| no twin (a robot that does as told) | 14.9 / 8.0 | 16.8 / 10.1 | 17.2 to 17.5 / 10.4 to 10.6 | 16.8 to 17.8 / 9.5 to 10.8 |
| the fitted lag | 14.5 / 7.9 | 15.0 / 8.2 | 15.3 to 15.4 / 8.5 | 15.1 to 15.8 / 8.1 to 8.8 |
| the three network twins | 14.3 / 7.8 | 14.8 / 8.0 | 15.0 to 15.1 / 8.2 to 8.3 | 14.8 to 15.4 / 7.9 to 8.6 |
| the three lag + network twins | 14.4 / 7.8 | 14.8 / 8.0 | 15.1 to 15.2 / 8.3 | 14.9 to 15.5 / 7.9 to 8.6 |

- **Without a twin it does not know the robot turns late**, and goes 2 to
  3 degrees past on every model that does. It is also the cheapest of all on
  those models (cost 128.2 at 15 on the fitted lag, MPC 129.6): it buys that
  with the swing it was told not to take.
- **Any of the twins teaches the lag**, and what was learned through one
  kind carries to the others: on a model it was not trained through, the
  largest swing is at most 0.6 degrees past the limit (0.8 for the one
  trained through the fitted lag alone). The feared failure, good on its
  own model and bad on the rest, did not show between these models. They
  are all fits to the same logs, though, so this is a weaker test than the
  robot.
- Trained through three twins at once it holds the limit a little better on
  the models it has not seen (at most 15.5 and 8.6) than trained through
  the fitted lag alone (15.8 and 8.8).

### Does it need the turn rate, or a memory?

Three controllers trained through the same three lag + network twins:

| What the controller is given | On the fitted lag: swing 15 / 8 | within 1 cm | cost | On the network twins: swing 15 / 8 | with wobble, worst |
|---|---|---|---|---|---|
| the two errors (eleven inputs): **the one in `models/`** | 14.8 / 8.0 | 42.0 / 69.7 cm | 131.1 / 188.8 | 14.9 to 15.3 / 8.0 to 8.5 | 15.8 / 8.9 |
| and the heading error's rate (twelve) | 14.8 / 8.0 | 42.5 / 70.8 cm | 131.7 / 191.1 | 14.9 to 15.5 / 7.9 to 8.6 | 16.0 / 9.2 |
| a memory: a GRU of 32 units, also given its own last answer and the rate over one packet | 15.0 / 8.2 | 41.4 / 68.6 cm | 130.2 / 187.2 | 15.1 to 15.3 / 8.1 to 8.3 | 15.6 / 8.6 |
| MPC, told of the lag, for scale | 15.0 / 8.0 | 40.9 / 67.5 cm | 130.0 / 187.0 | 15.0 to 15.1 / 8.0 to 8.1 | 15.3 / 8.3 |

- **The measured turn rate adds nothing.** With it the controller is a
  little later and no closer to the limit. A likely reason: one sample of
  the rate is noisy (0.7 deg/s against a limit of 6.2).
- **A memory helps.** The recurrent controller is half as far behind MPC
  told of the lag (0.5 and 1.1 cm instead of 1.1 and 2.2), costs what it
  costs to 0.2%, and varies least from twin to twin. It is given its own
  last answer and can remember the ones before, which is the part of the
  lag's state the errors do not show. The price: on the fitted lag it runs 0.2 degrees past at 8 where
  the feed-forward one does not, and the C++ follower cannot run it yet
  (the policy file and `PathPolicy` are feed-forward only).

### Why is it later than MPC?

Not settled. Two guesses were tested by training through the fitted lag
again, and neither is it:

| Trained through the fitted lag, twelve inputs | On the fitted lag: swing 15 / 8 | within 1 cm | cost | On the network twins: swing 15 / 8 |
|---|---|---|---|---|
| as above (6 s drives, with wobble, 3000 rounds) | 15.0 / 8.2 | 42.1 / 70.0 cm | 131.0 / 189.4 | 15.1 to 15.8 / 8.1 to 8.8 |
| 12 s drives (2000 rounds of 256) | 15.1 / 8.4 | 42.7 / 70.8 cm | 130.9 / 189.8 | 15.2 to 16.2 / 8.1 to 9.2 |
| no wobble (2000 rounds) | 15.1 / 8.5 | 41.9 / 70.1 cm | 130.5 / 189.4 | 15.2 to 16.2 / 8.2 to 9.2 |

- **Looking further ahead in training does not help.** MPC re-plans 6 s
  from every place; a 6 s training drive sees less and less ahead as it goes
  on. Doubling the drive changes nothing.
- **The wobble is not what makes it careful.** Without it the controller is
  as late, and it holds the limit less well on the twins it has not seen.
  (Both of these runs were also shorter, 2000 rounds, so "less well" may be
  the shorter training as much as the missing wobble.)
- What is left, untested: the limit is a charge and not a rule, so there is
  a slope towards the safe side all along it; and a feed-forward network of
  this size may not be able to hold a flat 15.0 for five seconds and then
  let go at the right moment as MPC's plan does. The recurrent controller
  getting closer points that way.

### Priced the way it was trained

The tables above use three drives and MPC's cost. Training used neither:
it used 2048 drives from everywhere, each divided by what LQR would charge,
with the charge for the swing and with the wobble. On held-back drives of
that kind, on the model trained through (lower is better):

| Trained through | LQR | MPC | MPC, told of the lag | the trained controller |
|---|---|---|---|---|
| no twin | 1.4132 | 0.9620 | 0.9689 | 0.9592 |
| the fitted lag | 1.5657 | 1.0660 | 1.0645 | 1.0601 |
| the three network twins | 1.6261 | 1.0791 | 1.0710 | 1.0667 |
| the three lag + network twins, twelve inputs | 1.6086 | 1.0610 | 1.0546 | 1.0506 |
| the same, eleven inputs (`models/`) | 1.6086 | 1.0610 | 1.0546 | 1.0526 |
| the same, with a memory | 1.6086 | 1.0610 | 1.0546 | 1.0514 |

By this measure each trained controller is 0.2 to 0.4% *cheaper* than the
better MPC. This price also charges for going past the swing limit, which
MPC's cost does not, and it is an average over places and paths the three
drives are not. So the two measures disagree about who is ahead, by a per
cent or so either way. The fair
reading: **it is about level with MPC, more careful about the swing limit,
and a centimetre or three later for it.** (LQR is far off only because it
has no swing limit to keep.)

### In the whole drive program, on a simulated floor robot

`extras/astra_drive/path_sim.sh dpc` runs the real drive program against
the simulated base on the floor (`fake_kobuki`), which is a fifth model, in
C++, that no controller was trained through. The same 2 m line:

| Simulated floor robot | Steered by | Largest swing 15 / 8 | Within 1 cm after |
|---|---|---|---|
| turns at once | MPC | 15.0 / 8.0 | 40.4 / 67.1 cm |
| turns at once | DPC | 14.7 / 7.8 | 42.4 / 70.8 cm |
| turns a quarter of a second late (`--floor-lag`) | MPC | 15.3 / 8.4 | 40.6 / 67.3 cm |
| turns a quarter of a second late | MPC, told of the lag | 15.0 / 8.0 | 41.1 / 67.8 cm |
| turns a quarter of a second late | DPC | 14.7 / 7.8 | 42.6 / 71.0 cm |

Every drive reached the end of the line within 0.6 mm, with no packet
handed to LQR (`fallbacks=0`). Without a swing limit: swing 23.2, within
1 cm after 32.8 cm (MPC 24.4, 31.4 cm). The curve on the late robot was
followed with 2 mm the largest sideways error and ended 0.7 mm off the path. `follow nn dpc`
refuses a swing limit of 3 or 60, a lag, and other weights, and says why.
The watcher's wait and the bumper stop it as they stop every controller.
The network with twelve inputs did the same drives: 14.2 / 7.7 on both
robots, within 1 cm after 43.2 to 43.4 and 72.7 to 72.9 cm.

Working out the turn rate took 4 to 8 us a packet for the network and 60 to
100 us for MPC on the machine this was run on. On the robot's Celeron MPC
takes 0.8 to 1.0 ms and the copies about 30 us; this network is the same
size as the copies.

`tests/test_policy.cpp` keeps this: both networks in `models/` must reach
the line on the simulated floor robot, late or not, at 8, 15 and 40 degrees,
within half a degree of the limit and a tenth further along than MPC at
most.

## What this does not show

- **Nothing here is the robot.** Every model is a fit to the same logs, at
  wheel speeds of 2.5 to 5 cm/s, and [twin.md](twin.md) says where those
  fits are weak (the network twins drift on headings over long drives; the
  logs have few sharp reversals).
- **One training run each.** Differences of a few tenths of a degree or a
  centimetre between two trained controllers may be the seed. The ones that
  are larger than that: no twin against any twin (2 degrees), and the
  memory against none (a centimetre).
- **One speed, one pair of weights.** Another speed or other weights need
  another training, as for the copies. MPC needs nothing.
- **A charge is not a promise.** MPC's plan cannot contain a swing past the
  limit on the model it plans with. This network was only made to dislike
  it, on the drives it saw.

## Next

1. **Drive it on the robot**, wheels up first, then the three paths of
   2026-12-27 beside MPC told of the lag:

   ```bash
   extras/astra_drive/path_sim.sh dpc          # on the robot's computer: no motion, a quarter of an hour
   WHERE=up extras/astra_drive/drive.sh start
   extras/astra_drive/drive.sh lqr 20 20
   extras/astra_drive/drive.sh follow nn dpc 15
   extras/astra_drive/drive.sh line 100 5      # wheels up: by=nn-dpc, fallbacks=0, no faults
   # then on the floor, as for the copies: follow nn dpc 15 and 8 with line 200 -10,
   # follow nn dpc 40 with line 150 -10, and the curve
   ```

   What to compare with: MPC at 8 degrees on the floor swung 8.3 and was
   within 1 cm after 67 cm. If the twin is right, this swings 8.0 to 8.5 and
   takes about 70 cm.
2. **The recurrent controller in C++**, if its centimetre is wanted: a GRU
   cell in `PathPolicy`, its state cleared when a path starts.
3. **Train through the S4 twin** when there is one, and drive each
   controller on the other kind of twin, as in the table above.
4. **Find what makes it let go early**: a harder charge near the limit, a
   wider network, more rounds. None of these has been tried.
