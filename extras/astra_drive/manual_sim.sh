#!/bin/bash
# Simulated runs only: steering by hand ("vel" requests) through kobuki_drive
# against fake_kobuki and a fake obstacle watcher. No robot, no camera, no
# browser: hold_vel.py plays the person holding a key. Needs only Python, so
# it runs on the robot's computer too (with the real base unplugged or not:
# it never opens the real port).
#
#   manual_sim.sh           all scenarios
#   manual_sim.sh drive     just the one named (drive, silence, refusals, stops, locks, mixing)
#
# B = the runtime's build folder (default: the robot's layout).
B=${B:-~/turtlebot2i-runtime-wip/build}
HERE=$(cd "$(dirname "$0")" && pwd)
W=$(mktemp -d /tmp/manual_sim.XXXXXX)
CP=47996   # watcher port
DP=47995   # command port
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
hold() { echo "> hold: vel $1 $2 for $3 s ${4:+($4)}"; python3 $HERE/hold_vel.py $DP "$@"; }
truth() { kill -USR1 $FP; sleep 0.1; echo "  $(grep '^truth' $W/fake.out | tail -1)"; }
end() {
  $B/kobuki_drive_cmd --port $DP quit > /dev/null; sleep 0.3
  kill $DR 2>/dev/null; [ -n "$WP" ] && kill $WP 2>/dev/null
  kill -INT $FP; wait 2>/dev/null
  echo "  drive program: $(tail -1 $W/drive.out)"
  echo "  $(tail -1 $W/fake.out)"
}
title() { echo; echo "=== $* ==="; }

drive() {
  title "drive a: straight for 10 s (W held). Should end about 0.5 m ahead, heading held"
  world "$FLOOR" "" "--log $W/hand.csv"
  hold 0.05 0 10; truth
  title "drive b: turn on the spot for 3 s (A held), then right for 3 s (D held)"
  hold 0 20 3; truth; hold 0 -20 3; truth
  title "drive c: forward with left for 4 s (W+A), then straight again without stopping"
  hold 0.0375 6.2 4 --no-goodbye; hold 0.05 0 3; truth
  # The recorded command against what the wheels did, over the whole log.
  python3 - $W/hand.csv <<'PY'
import csv, sys
rows = [r for r in csv.DictReader(open(sys.argv[1])) if r["kind"] == "m"]
asked = sum(float(r["v_asked_mm_s"]) for r in rows) * 0.02 / 1000
real = sum((float(r["left_mm_s"]) + float(r["right_mm_s"])) / 2 for r in rows) * 0.02 / 1000
corr = max(abs(float(r["w_target_deg_s"]) - float(r["w_asked_deg_s"])) for r in rows)
print("  %d log rows steered by hand; commands add up to %.3f m, encoders to %.3f m" % (len(rows), asked, real))
print("  largest heading correction on top of the person's command: %.2f deg/s" % corr)
PY
  title "drive d: a move asked for afterwards starts from where the robot now points"
  c fwd 0.10; truth
  end
}

silence() {
  title "silence a: the requests stop without a goodbye (page closed, Wi-Fi gone) while driving"
  world "$FLOOR" "" ""
  hold 0.05 0 2 --no-goodbye; truth; sleep 1; echo "  one second later:"; truth
  title "silence b: requests come too slowly to count as held (3 a second)"
  hold 0.05 0 2 --rate 3; truth
  title "silence c: one single request moves the robot for 0.3 s at most"
  c vel 0.05 0; sleep 1; truth
  end
}

refusals() {
  title "refusals a: reverse, nonsense, and what is over the limit"
  world "$FLOOR" "" ""
  c vel -0.05 0; c vel 0.05; c vel 5 0; c vel 0.05 400; c vel nan 0
  hold 0.10 0 2; echo "  (0.10 asked: scaled to the drive program's own --speed)"; truth
  title "refusals b: a move is running: steering is refused; steering is running: moves are refused"
  c --no-wait fwd 0.20; sleep 1; c vel 0.05 0; c vel 0 20; sleep 5
  ( sleep 1; echo "> (while a key is held) fwd 0.10 and turn 10:"; $B/kobuki_drive_cmd --port $DP fwd 0.10 | sed 's/^/  /'; $B/kobuki_drive_cmd --port $DP turn 10 | sed 's/^/  /' ) &
  hold 0.05 0 2.5; wait $!
  c status
  title "refusals c: the motion budget runs out while a key is held"
  end
  world "$FLOOR" "" "--budget-s 4"
  hold 0.05 0 6; c vel 0 20; c status
  end
}

stops() {
  title "stops a: something appears ahead while W is held (does not lock); turning still allowed"
  world "$FLOOR" "--block-at 4.5" ""; hold 0.05 0 4; hold 0 20 1.5; truth; end
  title "stops b: the watcher goes silent while W is held"
  world "$FLOOR" "--silent-at 4.5" ""; hold 0.05 0 4; end
  title "stops c: no watcher running: forward refused, turning allowed"
  world "$FLOOR" none ""; hold 0.05 0 1; hold 0.0375 6.2 1; hold 0 20 1.5; truth; end
  title "stops d: something 28 cm to the left appears while W is held"
  world "$FLOOR" "--left 280 --side-at 4.5" ""; hold 0.05 0 4; end
  title "stops e: 'stop' while a key is held: stays stopped until the key is let go"
  world "$FLOOR" "" ""
  ( sleep 1.5; echo "> stop (key still held)"; $B/kobuki_drive_cmd --port $DP stop | sed 's/^/  /' ) &
  hold 0.05 0 3.5; wait $!; truth
  echo "  key pressed afresh:"; hold 0.05 0 1.5; truth
  end
}

locks() {
  title "locks a: bumper while W is held latches; refused until cleared"
  world "$FLOOR --bump-at 4.5" "" ""; hold 0.05 0 4; sleep 0.5; hold 0.05 0 1; hold 0 20 1; c clear; hold 0.05 0 1.5; end
  title "locks b: cliff while W is held"
  world "$FLOOR --cliff-at 4.5" "" ""; hold 0.05 0 4; end
  title "locks c: left wheel jams while W is held"
  world "$FLOOR --jam-at 4.5" "" ""; hold 0.05 0 4; end
  title "locks d: encoders stop counting during a turn on the spot"
  world "$FLOOR --freeze-encoders-at 4.5" "" ""; hold 0 20 4; end
  title "locks e: stop file appears while W is held; the armed marker goes with it"
  world "$FLOOR" "" ""; (sleep 1.5; touch $W/stop) & hold 0.05 0 3
  echo "  armed marker: $([ -e $W/armed ] && echo present || echo gone)"
  rm -f $W/stop; hold 0.05 0 1; touch $W/armed; hold 0.05 0 1; c clear; hold 0.05 0 1.5; end
  title "locks f: not armed (as after a reboot)"
  world "$FLOOR" "" ""; rm -f $W/armed; hold 0.05 0 1; hold 0 20 1; end
  title "locks g: robot is propped up but the program was told it is on the floor"
  world "$FLOOR --wheels-up" "" ""; hold 0.05 0 1; end
  title "locks h: kill -9 of the drive program while W is held; the guard stops the wheels"
  world "$FLOOR" "" ""
  python3 $HERE/hold_vel.py $DP 0.05 0 4 > /dev/null & HP=$!
  sleep 2; kill -9 $DR 2>/dev/null; wait $DR 2>/dev/null
  sleep 0.5; echo "  half a second after the kill:"; truth
  sleep 1.5; echo "  two seconds after the kill (the same place = the wheels were stopped):"; truth
  wait $HP; kill $WP; kill -INT $FP; wait 2>/dev/null
}

mixing() {
  title "mixing: no raw gyro in the stream: no heading hold, still drives and stops"
  world "$FLOOR --no-gyro" "" ""; hold 0.05 0 4; truth; end
}

case "$1" in
  '') drive; silence; refusals; stops; locks; mixing ;;
  drive|silence|refusals|stops|locks|mixing) "$1" ;;
  *) sed -n '2,12p' "$0"; exit 2 ;;
esac
sleep 0.3
echo; echo "leftover processes: $(ps -eo stat=,args= | grep -E 'kobuki_drive|fake_kobuki|fake_watcher|hold_vel' | grep -vcE '^Z|grep')"
rm -rf $W
