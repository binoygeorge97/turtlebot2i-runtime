#!/bin/bash
# Simulated runs only: following a path with LQR, MPC, a neural network that
# copies one of them, or one trained through a model of the robot ("line" and
# "arc" requests)
# through kobuki_drive against fake_kobuki and a fake obstacle watcher. No
# robot, no camera. Needs only Python besides the build, so it runs on the
# robot's computer too: it never opens the real port.
#
#   path_sim.sh           all scenarios
#   path_sim.sh line      just the one named (line, curve, weights, mpc, lag, nn, dpc, stops, refusals)
#
# B = the runtime's build folder (default: the robot's layout).
# M = the folder with the trained networks (default: models/ of this repository).
# KEEP=1 keeps the working folder with the logs and prints where it is.
B=${B:-~/turtlebot2i-runtime-wip/build}
HERE=$(cd "$(dirname "$0")" && pwd)
M=${M:-$HERE/../../models}
W=$(mktemp -d /tmp/path_sim.XXXXXX)
CP=47994   # watcher port
DP=47993   # command port
# The floor as measured: big shortfall, right wheel covers 2% more ground,
# left wheel slower to start, a turn loses a tenth to scrub.
FLOOR="--shortfall 0.046 --right-scale 1.02 --left-lag 0.004 --turn-scrub 0.10"

world() {  # world "fake options" "watcher options (none = no watcher process)" "drive options"
  rm -f $W/stop $W/armed; touch $W/armed
  $B/fake_kobuki --quiet $1 > $W/fake.out 2>&1 & FP=$!
  WP=
  [ "$2" != none ] && { python3 $HERE/fake_watcher.py $CP $2 & WP=$!; }
  sleep 0.4
  PTS=$(grep -o '/dev/pts/[0-9]*' $W/fake.out)
  $B/kobuki_drive --port $PTS --on-floor --clear-port $CP --cmd-port $DP \
      --stop-file $W/stop --armed-file $W/armed $3 > $W/drive.out 2>&1 & DR=$!
  sleep 2.2   # 0.5 s listening, then long enough at rest to measure the gyro
}
c() { echo "> $*"; $B/kobuki_drive_cmd --port $DP --timeout 120 "$@" | sed 's/^/  /'; }
truth() { kill -USR1 $FP; sleep 0.1; echo "  $(grep '^truth' $W/fake.out | tail -1)"; }
end() {
  $B/kobuki_drive_cmd --port $DP quit > /dev/null; sleep 0.3
  kill $DR 2>/dev/null; [ -n "$WP" ] && kill $WP 2>/dev/null
  kill -INT $FP; wait 2>/dev/null
  echo "  drive program: $(tail -1 $W/drive.out)"
}
title() { echo; echo "=== $* ==="; }

line() {
  title "line a: a line 10 cm to the left, 1.2 m long. Should end about 1.2 m ahead, 0.10 m left, heading 0"
  world "$FLOOR" "" "--budget-s 200 --log $W/line.csv"
  c line 1.2 0.10; truth
  python3 $HERE/path_log.py $W/line.csv
  title "line b: straight ahead for 1 m from there. Should add 1 m ahead and nothing sideways"
  c line 1.0; truth
  end
}

curve() {
  title "curve: 30 cm straight, a 45 degree arc of 1 m radius to the left, 30 cm straight"
  echo "  should end about 1.22 m ahead, 0.51 m to the left, heading +45"
  world "$FLOOR" "" "--budget-s 200 --log $W/curve.csv"
  c --no-wait line 0.3; c --no-wait arc 1.0 45; c line 0.3; truth
  python3 $HERE/path_log.py $W/curve.csv
  end
}

stops() {
  title "stops a: something appears ahead while following and stays: stops at once, gives up after 10 s (does not lock)"
  world "$FLOOR" "--block-at 8" "--budget-s 200"
  ( sleep 7; truth; sleep 3; echo "  3 s later (the same place = it stopped at once):"; truth ) &
  c line 1.2 0.10; wait $!; truth; c status; end
  title "stops b: the watcher loses the floor for 2 s (the dark carpet): waits, then carries on to the end"
  world "$FLOOR" "--block-at 8 --clear-at 10" "--budget-s 200 --log $W/wait.csv"
  c line 1.2 0.10; truth; grep "path waiting\|path carries on" $W/drive.out | sed 's/^/  /'
  python3 $HERE/path_log.py $W/wait.csv
  end
  title "stops b2: the watcher goes silent while following, for good"
  world "$FLOOR" "--silent-at 8" "--budget-s 200"; c line 1.2; end
  title "stops c: bumper while following latches; refused until cleared"
  world "$FLOOR --bump-at 8" "" "--budget-s 200"; c line 1.2; c line 0.5; sleep 0.5; c clear; c line 0.3; end
  title "stops d: 'stop' while following"
  world "$FLOOR" "" "--budget-s 200"
  ( sleep 4; echo "> stop"; $B/kobuki_drive_cmd --port $DP stop | sed 's/^/  /' ) &
  c line 1.2 -0.10; wait $!; truth; end
  title "stops e: the stop file appears while following; the armed marker goes with it"
  world "$FLOOR" "" "--budget-s 200"; (sleep 4; touch $W/stop) & c line 1.2
  echo "  armed marker: $([ -e $W/armed ] && echo present || echo gone)"; end
  title "stops f: left wheel jams while following"
  world "$FLOOR --jam-at 8" "" "--budget-s 200"; c line 1.2; end
  title "stops g: the motion budget runs out while following"
  world "$FLOOR" "" "--budget-s 5"; c line 1.2; end
  title "stops h: kill -9 of the drive program while following; the guard stops the wheels"
  world "$FLOOR" "" "--budget-s 200"
  $B/kobuki_drive_cmd --port $DP --no-wait line 1.2 > /dev/null
  sleep 3; kill -9 $DR 2>/dev/null; wait $DR 2>/dev/null
  sleep 0.5; echo "  half a second after the kill:"; truth
  sleep 1.5; echo "  two seconds after the kill (the same place = the wheels were stopped):"; truth
  kill $WP; kill -INT $FP; wait 2>/dev/null
}

weights() {
  title "weights: the same line (10 cm to the right, 1.5 m) with gentle, usual and keen weights"
  world "$FLOOR" "" "--budget-s 300 --log $W/weights.csv"
  c lqr; c lqr 0.001 20; c lqr 0.05
  for SET in "0.10 20" "0.05 20" "0.02 20"; do
    c lqr $SET; c line 1.5 -0.10; python3 $HERE/path_log.py $W/weights.csv
  done
  ( sleep 1; echo "> (while following) lqr 0.10 20"; $B/kobuki_drive_cmd --port $DP lqr 0.10 20 | sed 's/^/  /' ) &
  c line 0.2; wait $!
  end
}

mpc() {
  title "mpc a: the same line (10 cm to the right, 2 m) with keen weights: LQR, MPC, MPC with the swing held to 15 degrees"
  world "$FLOOR" "" "--budget-s 400 --log $W/mpc.csv"
  c lqr 0.02 20; c follow
  for HOW in "lqr" "mpc" "mpc 15"; do
    c follow $HOW; c line 2.0 -0.10; python3 $HERE/path_log.py $W/mpc.csv
  done
  title "mpc b: what 'follow' refuses"
  c follow pid; c follow mpc 0; c follow mpc 90; c follow lqr 15
  ( sleep 1; echo "> (while following) follow lqr"; $B/kobuki_drive_cmd --port $DP follow lqr | sed 's/^/  /' ) &
  c line 0.2; wait $!
  end
  title "mpc c: the curve, steered by MPC from the start (--follow mpc)"
  echo "  should end about 1.22 m ahead, 0.51 m to the right, heading -45"
  world "$FLOOR" "" "--budget-s 200 --follow mpc --log $W/mpc_curve.csv"
  c --no-wait line 0.3; c --no-wait arc 1.0 -45; c line 0.3; truth
  python3 $HERE/path_log.py $W/mpc_curve.csv
  end
  title "mpc d: the stops are the same with MPC: the watcher loses the floor for 2 s, then a bumper"
  world "$FLOOR --bump-at 20" "--block-at 8 --clear-at 10" "--budget-s 200 --follow mpc --mpc-swing 15 --log $W/mpc_stop.csv"
  c line 1.2 0.10; grep "path waiting\|path carries on" $W/drive.out | sed 's/^/  /'
  c line 0.5; sleep 0.5; c clear; c status
  echo "  log columns: $(head -1 $W/mpc_stop.csv | tr ',' ' ' | wc -w), rows by state: $(tail -n +2 $W/mpc_stop.csv | awk -F, '{n[$32]++} END {for (k in n) printf "%s=%d ", k, n[k]}')"
  end
}

lag() {
  title "lag a: a robot whose turning answers a quarter of a second late, as on the floor. Keen weights, 2 m line 10 cm to the right"
  echo "  the swing is held to 15 and then 8 degrees, each first with the plan as first driven (lag 0), then told of the lag (0.26 s)"
  echo "  on the floor the nose reached 15.5 and 8.3 with lag 0. Told of the lag it should stay at 15.0 and 8.0"
  world "$FLOOR --floor-lag" "" "--budget-s 400 --log $W/lag.csv"
  c lqr 0.02 20
  for HOW in "mpc 15 0" "mpc 15 0.26" "mpc 8 0" "mpc 8 0.26"; do
    c follow $HOW; c line 2.0 -0.10; python3 $HERE/path_log.py $W/lag.csv
  done
  title "lag b: what 'follow' refuses, and the lag is kept until it is changed"
  c follow mpc 15 0.9; c follow mpc 15 -1; c follow lqr 15 0.26; c follow mpc; c follow mpc 15 0; c follow lqr; c follow mpc
  end
  title "lag c: the curve and the stops with the lag in the plan from the start (--mpc-lag 0.26)"
  echo "  should end about 1.22 m ahead, 0.51 m to the right, heading -45"
  world "$FLOOR --floor-lag" "" "--budget-s 200 --follow mpc --mpc-lag 0.26 --log $W/lag_curve.csv"
  c --no-wait line 0.3; c --no-wait arc 1.0 -45; c line 0.3; truth
  python3 $HERE/path_log.py $W/lag_curve.csv
  end
  world "$FLOOR --floor-lag --bump-at 20" "--block-at 8 --clear-at 10" "--budget-s 200 --follow mpc --mpc-swing 15 --mpc-lag 0.26 --log $W/lag_stop.csv"
  c line 1.2 0.10; grep "path waiting\|path carries on" $W/drive.out | sed 's/^/  /'
  c line 0.5; sleep 0.5; c clear; c status
  grep "steered by\|path_summary\|path:" $W/drive.out | head -4 | cut -c1-400 | sed 's/^/  /'
  end
}

nn() {
  title "nn a: the same line (10 cm to the right, 2 m, keen weights), each controller and then the network that copies it"
  echo "  each pair should agree: swing within half a degree, within 1 cm after the same distance to a centimetre"
  world "$FLOOR" "" "--budget-s 600 --policy-dir $M --log $W/nn.csv"
  grep "^network" $W/drive.out | sed 's/^/  /'
  c lqr 0.02 20
  for HOW in "lqr" "nn lqr" "mpc 40" "nn mpc 40" "mpc 15" "nn mpc 15" "mpc 8" "nn mpc 8"; do
    c follow $HOW; c line 2.0 -0.10; python3 $HERE/path_log.py $W/nn.csv
  done
  title "nn b: what 'follow nn' refuses: a controller there is no copy of, a swing limit the copy never saw, other weights"
  c follow nn; c follow nn pid; c follow nn lqr 15; c follow nn mpc 3; c follow nn mpc 60; c follow nn mpc 15 0.9; c follow
  c follow lqr; c lqr 0.05 20; c follow nn lqr; c follow nn mpc 15; c follow
  echo "  and weights changed after a network was chosen: the path is refused, not driven by a network that does not fit"
  c lqr 0.02 20; c follow nn mpc 15; c lqr 0.05 20; c follow; c line 0.5; c lqr 0.02 20
  ( sleep 1; echo "> (while following) follow nn lqr"; $B/kobuki_drive_cmd --port $DP follow nn lqr | sed 's/^/  /' ) &
  c line 0.2; wait $!
  end
  title "nn c: no --policy-dir: 'follow nn' is refused and nothing changes"
  world "$FLOOR" "" "--budget-s 200"; c follow nn lqr; c follow nn mpc 15; c follow; end
  title "nn d: the curve, steered by the copy of MPC"
  echo "  should end about 1.22 m ahead, 0.51 m to the right, heading -45"
  world "$FLOOR" "" "--budget-s 200 --lqr-y-tol 0.02 --policy-dir $M --log $W/nn_curve.csv"
  c follow nn mpc; c --no-wait line 0.3; c --no-wait arc 1.0 -45; c line 0.3; truth
  python3 $HERE/path_log.py $W/nn_curve.csv
  end
  title "nn e: the stops are the same with a network: the watcher loses the floor for 2 s, then a bumper"
  world "$FLOOR --bump-at 20" "--block-at 8 --clear-at 10" "--budget-s 200 --lqr-y-tol 0.02 --policy-dir $M --log $W/nn_stop.csv"
  c follow nn mpc 15
  c line 1.2 0.10; grep "path waiting\|path carries on" $W/drive.out | sed 's/^/  /'
  c line 0.5; sleep 0.5; c clear; c status
  echo "  rows by who steered and state: $(tail -n +2 $W/nn_stop.csv | awk -F, '{n[$33 $32]++} END {for (k in n) printf "%s=%d ", k, n[k]}')"
  end
  title "nn f: a robot whose turning answers a quarter of a second late: the copy of MPC told of the lag, like MPC"
  echo "  both should hold the swing at 15.0 and then 8.0"
  world "$FLOOR --floor-lag" "" "--budget-s 400 --lqr-y-tol 0.02 --policy-dir $M --log $W/nn_lag.csv"
  for HOW in "mpc 15 0.26" "nn mpc 15 0.26" "mpc 8 0.26" "nn mpc 8 0.26"; do
    c follow $HOW; c line 2.0 -0.10; python3 $HERE/path_log.py $W/nn_lag.csv
  done
  end
}

dpc() {
  title "dpc a: the same line (10 cm to the right, 2 m, keen weights): MPC, then the network trained through a model of the robot"
  echo "  no controller was copied, so the pairs need not agree. Each should hold its swing limit and end on the line"
  world "$FLOOR" "" "--budget-s 600 --policy-dir $M --log $W/dpc.csv"
  grep "^network" $W/drive.out | sed 's/^/  /'
  c lqr 0.02 20
  for HOW in "mpc 40" "nn dpc 40" "mpc 15" "nn dpc 15" "mpc 8" "nn dpc 8"; do
    c follow $HOW; c line 2.0 -0.10; python3 $HERE/path_log.py $W/dpc.csv
  done
  title "dpc b: what 'follow nn dpc' refuses: a swing limit it never saw, a lag (it takes none), other weights"
  c follow nn dpc 3; c follow nn dpc 60; c follow nn dpc 15 0.26; c follow
  c follow lqr; c lqr 0.05 20; c follow nn dpc 15; c follow; c lqr 0.02 20
  end
  title "dpc c: a robot whose turning answers a quarter of a second late: MPC as first driven, MPC told of the lag, and the dpc network, which is told nothing"
  echo "  on the floor MPC's nose reached 15.5 and 8.3 with lag 0"
  world "$FLOOR --floor-lag" "" "--budget-s 600 --lqr-y-tol 0.02 --policy-dir $M --log $W/dpc_lag.csv"
  for HOW in "mpc 15 0" "mpc 15 0.26" "nn dpc 15" "mpc 8 0" "mpc 8 0.26" "nn dpc 8"; do
    c follow $HOW; c line 2.0 -0.10; python3 $HERE/path_log.py $W/dpc_lag.csv
  done
  end
  title "dpc d: the curve, on the robot that turns late"
  echo "  should end about 1.22 m ahead, 0.51 m to the right, heading -45"
  world "$FLOOR --floor-lag" "" "--budget-s 200 --lqr-y-tol 0.02 --policy-dir $M --log $W/dpc_curve.csv"
  c follow nn dpc; c --no-wait line 0.3; c --no-wait arc 1.0 -45; c line 0.3; truth
  python3 $HERE/path_log.py $W/dpc_curve.csv
  end
  title "dpc e: the stops are the same: the watcher loses the floor for 2 s, then a bumper"
  world "$FLOOR --bump-at 20" "--block-at 8 --clear-at 10" "--budget-s 200 --lqr-y-tol 0.02 --policy-dir $M --log $W/dpc_stop.csv"
  c follow nn dpc 15
  c line 1.2 0.10; grep "path waiting\|path carries on" $W/drive.out | sed 's/^/  /'
  c line 0.5; sleep 0.5; c clear; c status
  echo "  rows by who steered and state: $(tail -n +2 $W/dpc_stop.csv | awk -F, '{n[$33 $32]++} END {for (k in n) printf "%s=%d ", k, n[k]}')"
  end
}

refusals() {
  title "refusals a: what is not a path this robot follows"
  world "$FLOOR" "" "--budget-s 200"
  c line 0; c line 3; c line 1 0.5; c arc 0.2 45; c arc 1.0 0; c arc 1.0; c line nan
  title "refusals b: one way of driving at a time"
  c --no-wait line 1.0; sleep 1; c fwd 0.10; c turn 10; c vel 0.05 0; c line 0.5 0.05; c line 2.0; c status; c stop
  c --no-wait fwd 0.20; sleep 0.5; c line 0.5; sleep 6
  end
  title "refusals c: no watcher running: a path is refused"
  world "$FLOOR" none ""; c line 0.5; end
}

case "$1" in
  '') line; curve; weights; mpc; lag; nn; dpc; stops; refusals ;;
  line|curve|weights|mpc|lag|nn|dpc|stops|refusals) "$1" ;;
  *) sed -n '2,14p' "$0"; exit 2 ;;
esac
sleep 0.3
echo; echo "leftover processes: $(ps -eo stat=,args= | grep -E 'kobuki_drive|fake_kobuki|fake_watcher' | grep -vcE '^Z|grep')"
if [ -n "$KEEP" ]; then echo "logs kept in $W"; else rm -rf $W; fi
