#!/bin/bash
# Trains the two networks that steer along a path in place of LQR and MPC,
# from nothing to models/path_policy_lqr.txt and models/path_policy_mpc.txt.
# Simulation and arithmetic only: nothing here can talk to the robot.
#
#   train.sh            both
#   train.sh mpc        just the copy of MPC (or: lqr)
#
# What it does, for each teacher:
#   1. asks the teacher at a million random places           (path_policy_data --samples)
#   2. trains the network on those                           (train_path_policy.py)
#   3. three times: lets the network drive 400 random paths on a simple
#      simulated robot, asks the teacher what it would have done at each
#      place the network got to, adds that to the data and trains on
#      (path_policy_data --rollouts; "DAgger")
#   4. measures the result against the teacher               (path_policy_data --check)
#
# B = the build folder, W = where the data goes (about 150 MB), Y_TOL and
# HEADING_TOL = the weights the teacher uses (default 0.02 20, "keen").
# Needs Python with numpy and PyTorch. About 10 minutes on four cores.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
B=${B:-$ROOT/build}
W=${W:-/tmp/path_policy}
Y_TOL=${Y_TOL:-0.02}
HEADING_TOL=${HEADING_TOL:-20}
mkdir -p "$W" "$ROOT/models"

one() {  # one TEACHER "HIDDEN LAYERS"
  local T=$1 HIDDEN=$2
  local data="$B/path_policy_data --teacher $T --y-tol $Y_TOL --heading-tol $HEADING_TOL"
  local train="python3 $ROOT/python/train_path_policy.py --hidden $HIDDEN"
  echo; echo "=== copy of $T: a million random places ==="
  $data --out $W/${T}_places.bin --samples 1000000 --seed 1
  $train --data $W/${T}_places.bin --out $W/${T}_0.txt --epochs 40
  local files="$W/${T}_places.bin"
  for ROUND in 1 2 3; do
    echo; echo "=== copy of $T: round $ROUND of the network's own drives ==="
    # In the first round the teacher steers a third of the drives, so that
    # its own way of driving is in the data as well.
    $data --out $W/${T}_drives_$ROUND.bin --rollouts 400 --policy $W/${T}_$((ROUND - 1)).txt \
        --seed $ROUND --teacher-drives $([ $ROUND = 1 ] && echo 0.33 || echo 0)
    files="$files $W/${T}_drives_$ROUND.bin"
    $train --data $files --start $W/${T}_$((ROUND - 1)).txt --out $W/${T}_$ROUND.txt \
        --epochs 20 --rate 1e-3
  done
  cp $W/${T}_3.txt $ROOT/models/path_policy_$T.txt
  echo; echo "=== copy of $T: how well it copies ==="
  $data --check $ROOT/models/path_policy_$T.txt --seed 99
}

case "$1" in
  '') one lqr "32 32"; one mpc "64 64" ;;
  lqr) one lqr "32 32" ;;
  mpc) one mpc "64 64" ;;
  *) sed -n '2,21p' "$0"; exit 2 ;;
esac
