#!/bin/bash
# Simulated runs only: kobuki_drive against fake_kobuki on a pseudo terminal
# and a fake obstacle watcher. No robot, no camera.
#
#   drive_sim.sh            all scenarios
#   drive_sim.sh path       just the one named (path, small, rolling, stops, locks, watcher)
#
# "watcher" runs the real astra_guard program, built against a stand-in for
# the camera SDK that plays drawn scenes (sim/OpenNI.h), together with
# kobuki_drive. It needs this folder as it is in the repository.
#
# B = the runtime's build folder (default: the robot's layout).
# SRC = the runtime's src folder (default: next to this folder, else the robot's layout).
B=${B:-~/turtlebot2i-runtime-wip/build}
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=${SRC:-$HERE/../../src}; [ -d "$SRC" ] || SRC=~/turtlebot2i-runtime-wip/src
W=$(mktemp -d /tmp/drive_sim.XXXXXX)
CP=47998   # watcher port
DP=47997   # command port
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
c() { echo "> $*"; $B/kobuki_drive_cmd --port $DP "$@" | sed 's/^/  /'; }
truth() { kill -USR1 $FP; sleep 0.1; echo "  $(grep '^truth' $W/fake.out | tail -1)"; }
end() {
  $B/kobuki_drive_cmd --port $DP quit > /dev/null; sleep 0.3
  kill $DR 2>/dev/null; [ -n "$WP" ] && kill $WP 2>/dev/null
  kill -INT $FP; wait 2>/dev/null
  echo "  drive program: $(tail -1 $W/drive.out)"
  echo "  $(tail -1 $W/fake.out)"
}
title() { echo; echo "=== $* ==="; }

path() {
  title "path: the floor drive again (9 steps of 20 cm, 5 turns), one program for all of it"
  world "$FLOOR" "" "--budget-s 120 --log $W/path.csv"
  c turn 10; c turn -10
  c fwd 0.20; c fwd 0.20; c fwd 0.20
  c turn -6; c fwd 0.20
  c turn 12; c fwd 0.20
  c turn -8
  c fwd 0.20; c fwd 0.20; c fwd 0.20; c fwd 0.20
  truth; echo "  asked for: 1.80 m along the path, net turn -2 deg"
  echo "  log rows: $(wc -l < $W/path.csv)"
  end
}

small() {
  title "small: turns that used to do nothing"
  world "$FLOOR" "" ""
  for a in 2 4 6 -3 -5 8; do c turn $a; truth; done
  end
}

rolling() {
  title "rolling: four 20 cm steps sent before each one ends, so the robot never stops"
  world "$FLOOR" "" "--log $W/roll.csv"
  c --no-wait fwd 0.20; sleep 2.5
  c --no-wait fwd 0.20; sleep 4
  c --no-wait fwd 0.20; sleep 4
  c fwd 0.20
  truth
  # Slowest forward speed between the first second and the last second of the move.
  python3 - $W/roll.csv <<'PY'
import csv, sys
rows = [r for r in csv.DictReader(open(sys.argv[1]))]
t0, t1 = float(rows[0]["t_s"]), float(rows[-1]["t_s"])
mid = [(float(r["left_mm_s"]) + float(r["right_mm_s"])) / 2 for r in rows
       if t0 + 1.0 < float(r["t_s"]) < t1 - 1.5]
print("  %d rows over %.1f s; slowest speed mid-run %.0f mm/s" % (len(rows), t1 - t0, min(mid)))
PY
  end
}

stops() {
  title "stops a: obstacle appears mid-move (does not lock)"
  world "$FLOOR" "--block-at 4.5" ""; c fwd 0.20; c fwd 0.10; c turn 5; end
  title "stops b: watcher goes silent mid-move"
  world "$FLOOR" "--silent-at 4.5" ""; c fwd 0.20; end
  title "stops c: no watcher running at all"
  world "$FLOOR" none ""; c fwd 0.20; c turn 5; end
  title "stops d: something 28 cm to the left appears mid-move"
  world "$FLOOR" "--left 280 --side-at 4.5" ""; c fwd 0.20; c status; end
  title "stops e: 45 cm of room on both sides is fine; an old 12-byte watcher still works"
  world "$FLOOR" "--left 450 --right 450" ""; c fwd 0.10; end
  world "$FLOOR" "--old" ""; c fwd 0.10; c status; end
  title "stops f: stop asked for mid-move, then carry on"
  world "$FLOOR" "" ""; c --no-wait fwd 0.20; sleep 1.5; c stop; sleep 0.8; c fwd 0.05; end
  title "stops g: the motion budget runs out mid-move"
  world "$FLOOR" "" "--budget-s 6"; c fwd 0.20; c fwd 0.20; c turn 5; end
  title "stops h: one move waits in line, a third is refused"
  world "$FLOOR" "" ""; c --no-wait fwd 0.10; c --no-wait turn 10; c --no-wait turn 10; sleep 6; c status; truth; end
}

locks() {
  title "locks a: bumper mid-move latches; refused until cleared"
  world "$FLOOR --bump-at 4.5" "" ""; c fwd 0.20; sleep 1.2; c fwd 0.10; c turn 5; c clear; c fwd 0.05; end
  title "locks b: clear is refused while the bumper is still pressed"
  world "$FLOOR --bump-at 4.5" "" ""; c fwd 0.20; c clear; end
  title "locks c: cliff mid-move"
  world "$FLOOR --cliff-at 4.5" "" ""; c fwd 0.20; end
  title "locks d: left wheel jams mid-move"
  world "$FLOOR --jam-at 4.5" "" ""; c fwd 0.20; end
  title "locks e: encoders stop counting mid-turn"
  world "$FLOOR --freeze-encoders-at 3.6" "" ""; c turn 60; end
  title "locks f: stop file appears mid-move; the armed marker goes with it"
  world "$FLOOR" "" ""; (sleep 1.5; touch $W/stop) & c fwd 0.20; sleep 0.3
  echo "  armed marker: $([ -e $W/armed ] && echo present || echo gone)"
  rm -f $W/stop; c fwd 0.05; touch $W/armed; c fwd 0.05; c clear; c fwd 0.05; end
  title "locks g: not armed (as after a reboot)"
  world "$FLOOR" "" ""; rm -f $W/armed; c fwd 0.05; c turn 5; end
  title "locks h: robot is propped up but the program was told it is on the floor"
  world "$FLOOR --wheels-up" "" ""; c fwd 0.05; end
  title "locks i: no raw gyro in the stream (falls back to the encoders)"
  world "$FLOOR --no-gyro" "" ""; c fwd 0.10; c turn 10; truth; end
  title "locks j: kill -9 of the drive program mid-move; the guard stops the wheels"
  $B/fake_kobuki --quiet $FLOOR > $W/fake.out 2>&1 & FP=$!
  python3 $HERE/fake_watcher.py $CP & WP=$!
  sleep 0.4; PTS=$(grep -o '/dev/pts/[0-9]*' $W/fake.out); touch $W/armed
  $B/kobuki_drive --port $PTS --on-floor --clear-port $CP --cmd-port $DP --armed-file $W/armed > $W/drive.out 2>&1 & DR=$!
  sleep 2.2; c --no-wait fwd 0.20; sleep 2; kill -9 $DR 2>/dev/null; wait $DR 2>/dev/null
  sleep 0.5; echo "  half a second after the kill:"; truth
  sleep 1.5; echo "  two seconds after the kill (the same place = the wheels were stopped):"; truth
  kill $WP; kill -INT $FP; wait 2>/dev/null
  title "locks k: a second drive program cannot start beside the first"
  world "$FLOOR" "" ""
  $B/kobuki_drive --port $PTS --on-floor --clear-port 47996 --cmd-port $DP 2>&1 | sed 's/^/  /'
  end
  title "locks l: started without saying whether anything is watching"
  $B/kobuki_drive --port /dev/null --on-floor 2>&1 | sed 's/^/  /'
}

# ---- The real watcher program on drawn scenes --------------------------------
# A scene line is: FRAMES CAMERA_HEIGHT TILT_DOWN [X0 X1 Z0 Z1 HEIGHT]...  (30 frames = 1 s)
wworld() {  # wworld "scene lines" "watcher options" "fake options" "drive options"
  rm -f $W/stop $W/armed; touch $W/armed
  printf '%b' "$1" > $W/scene.txt
  $B/fake_kobuki --quiet $3 > $W/fake.out 2>&1 & FP=$!
  TB_FAKE_ASTRA=$W/scene.txt $W/astra_guard_sim --port $CP --out $W $2 > $W/guard.out 2>&1 & WP=$!
  sleep 0.4
  PTS=$(grep -o '/dev/pts/[0-9]*' $W/fake.out)
  $B/kobuki_drive --port $PTS --clear-port $CP --cmd-port $DP \
      --stop-file $W/stop --armed-file $W/armed $4 > $W/drive.out 2>&1 & DR=$!
  sleep 2.2
}
wlog() { grep -vE "^(CLEAR|BLOCKED|BLIND|MOVED|EMPTY|depth streaming|processor:)" $W/guard.out | sed 's/^/  watcher: /'; }
wlast() { sleep 1.1; echo "  watcher: $(tail -1 $W/guard.out)"; }  # it reports once a second

watcher() {
  g++ -std=c++17 -O2 -I$HERE/sim -I$SRC $HERE/astra_guard.cpp -o $W/astra_guard_sim -lrt || { echo "could not build the watcher"; return 1; }
  FLOORCAM="0.34 6.5"

  title "watcher a: clear floor; a box appears 70 cm ahead during the second move; then it is taken away"
  wworld "330 $FLOORCAM\n150 $FLOORCAM -0.15 0.15 0.70 0.90 0.30\n9000 $FLOORCAM\n" "" "$FLOOR" "--on-floor"
  c fwd 0.20; c fwd 0.20; wlast; c fwd 0.05; sleep 6; c fwd 0.10; wlog; end

  title "watcher b: a table leg 28 cm to the left of the path"
  wworld "9000 $FLOORCAM -0.33 -0.28 0.85 0.90 0.60\n" "" "$FLOOR" "--on-floor"
  c fwd 0.10; c status | grep -o "watcher=.*"; c turn -10; end

  title "watcher c: an aisle with 45 cm on the left and 60 cm on the right is fine"
  wworld "9000 $FLOORCAM -0.55 -0.45 0 4 1.0  0.60 0.70 0 4 0.5\n" "" "$FLOOR" "--on-floor"
  c fwd 0.10; c status | grep -o "watcher=.*"; end

  title "watcher d: the robot's case. Propped up, a big bag in view at start-up, as on 2026-12-24"
  wworld "9000 0.43 6.5 -1.5 1.5 0.3 3.0 0.31\n" "--propped" "--wheels-up" "--wheels-off-floor"
  wlog; echo "  watcher exit code: $(wait $WP; echo $?)"; WP=; c fwd 0.10; end

  title "watcher e: started on a lower bag that passes for the floor; the bag is taken away; no restart"
  wworld "240 0.43 6.5 -1.5 1.5 0.3 3.0 0.10\n9000 0.43 6.5\n" "--propped" "--wheels-up" "--wheels-off-floor"
  c fwd 0.05; sleep 3.4; wlast; c fwd 0.05; sleep 1.5; c fwd 0.05; wlog; end

  title "watcher f: on the floor but told nothing, with the robot really on a 10 cm prop"
  wworld "9000 0.44 6.5\n" "" "$FLOOR" "--on-floor"
  wlog; c fwd 0.10; end

  title "watcher g: camera knocked 3.5 degrees down (taken up by itself), then knocked right out of place"
  wworld "240 $FLOORCAM\n240 0.34 10.0\n9000 0.34 17.0\n" "" "$FLOOR" "--on-floor"
  c fwd 0.05; sleep 6; c fwd 0.05; sleep 5; c fwd 0.05; sleep 6; wlog; end

  title "watcher h: the robot has turned to face a platform 8 cm high that fills its view"
  wworld "240 $FLOORCAM\n9000 $FLOORCAM -2 2 0.3 4 0.08\n" "" "$FLOOR" "--on-floor"
  c fwd 0.05; sleep 8; c fwd 0.05; wlog | tail -4; end

  title "watcher i: the camera re-mounted 10 degrees further down, and the watcher told so; a box appears"
  wworld "240 0.34 16.5
9000 0.34 16.5 -0.15 0.15 0.70 0.90 0.30
" "--camera-tilt-down 16.5" "$FLOOR" "--on-floor"
  c fwd 0.10; sleep 4; c fwd 0.10; wlog; end

  title "watcher j: the same camera, but the watcher still told the old mounting"
  wworld "9000 0.34 16.5
" "" "$FLOOR" "--on-floor"
  wlog; c fwd 0.10; end

  # A thing nearer than the camera can measure returns nothing. 6 cm wide, it
  # hides too little of the floor for the floor-share rule.
  LEG="-0.03 0.03 0.33 0.37 0.60"
  title "watcher k: a chair leg 35 cm ahead appears, floor-share rule (the default): not noticed"
  wworld "150 $FLOORCAM\n9000 $FLOORCAM $LEG\n" "" "$FLOOR" "--on-floor"
  c fwd 0.05; sleep 3; wlast; c fwd 0.05; end

  title "watcher l: the same with --blind-rule dark-stretch: refused after a second, and clear again when it is gone"
  wworld "150 $FLOORCAM\n150 $FLOORCAM $LEG\n9000 $FLOORCAM\n" "--blind-rule dark-stretch" "$FLOOR" "--on-floor"
  c fwd 0.05; sleep 3; wlast; c fwd 0.05; sleep 3.5; c fwd 0.05; wlog; end
}

case "$1" in
  '') path; small; rolling; stops; locks; watcher ;;
  path|small|rolling|stops|locks|watcher) "$1" ;;
  *) sed -n '2,8p' "$0"; exit 2 ;;
esac
sleep 0.3
echo; echo "leftover processes: $(ps -eo stat=,args= | grep -E 'kobuki_drive|fake_kobuki|fake_watcher' | grep -vcE '^Z|grep')"
rm -rf $W
