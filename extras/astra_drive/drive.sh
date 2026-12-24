#!/bin/bash
# Look, one short move, stop. Every move goes through kobuki_wheel_test with
# all its stops, the obstacle watcher (forward moves) and the stop file.
#
#   drive.sh start            start the obstacle watcher, reset the motion budget
#   drive.sh look             save and convert a picture from the watcher
#   drive.sh fwd CM           forward, at most 20 cm
#   drive.sh left DEG         turn left, at most 30 degrees
#   drive.sh right DEG        turn right, at most 30 degrees
#   drive.sh status           watcher state, budget used, stop file
#   drive.sh end              stop the watcher
#   drive.sh release          ONLY on the operator's word: remove the stop file and arm
#   drive.sh lock             lock again
#
# Moves need two things: the stop file absent, and the "armed" marker present.
# Both live in /tmp, so after a reboot there is no marker and the robot is
# locked. A press of the stop key creates the stop file and that also drops
# the marker.
#
# WHERE=up makes it a wheels-up test (default is the floor).
B=~/turtlebot2i-runtime-wip/build
G=~/orbbec-openni/guard
D=~/tools/drive
STOP=/tmp/tb_stop
ARMED=/tmp/tb_armed
[ -e $STOP ] && rm -f $ARMED
PORT=47800
BUDGET_S=60
mkdir -p $D
watcher_pid() { pgrep -x astra_guard; }
used() { cat $D/used_s 2>/dev/null || echo 0; }
look() {
  local p; p=$(watcher_pid) || { echo "watcher is not running"; return 1; }
  rm -f $G/guard_status.txt
  kill -USR1 $p
  for i in 1 2 3 4 5 6 7 8 9 10; do [ -f $G/guard_status.txt ] && break; sleep 0.1; done
  cat $G/guard_status.txt 2>/dev/null || { echo "no snapshot"; return 1; }
  python3 ~/tools/astra_png.py $G/guard_colour.ppm $G/guard_depth.pgm $D/view.png >/dev/null && echo "picture: $D/view.png"
}
case "$1" in
  start)
    if watcher_pid >/dev/null; then echo "watcher already running"; else
      cd $G || exit 1
      setsid nohup ./astra_guard --out $G --port $PORT > $D/guard.log 2>&1 < /dev/null &
      sleep 5
    fi
    grep -E "floor found|watching|CANNOT" $D/guard.log; tail -1 $D/guard.log
    watcher_pid >/dev/null || { echo "WATCHER DID NOT START"; exit 1; }
    echo 0 > $D/used_s; : > $D/moves.log
    ;;
  look) look ;;
  status)
    watcher_pid >/dev/null && tail -1 $D/guard.log || echo "watcher is not running"
    echo "motion used: $(used) of $BUDGET_S s; stop file: $([ -e $STOP ] && echo PRESENT || echo absent); $([ -e $ARMED ] && echo ARMED || echo LOCKED)"
    ;;
  end)
    p=$(watcher_pid) && kill -INT $p && echo "watcher stopped" || echo "watcher was not running"
    echo "motion used: $(used) s"; cat $D/moves.log 2>/dev/null
    ;;
  release) rm -f $STOP; touch $ARMED; echo "released and armed" ;;
  lock) rm -f $ARMED; touch $STOP; echo "locked" ;;
  fwd|left|right)
    [ -e $ARMED ] || { echo "NOT MOVING: locked (stop pressed, or not released since boot)"; exit 5; }
    AMOUNT=$2
    case "$AMOUNT" in ''|*[!0-9]*) echo "give a whole number"; exit 2;; esac
    if [ "$1" = fwd ]; then
      [ "$AMOUNT" -ge 1 ] && [ "$AMOUNT" -le 20 ] || { echo "forward is 1..20 cm"; exit 2; }
      MOVE="--distance $(echo "scale=3; $AMOUNT/100" | bc) --clear-port $PORT"
      watcher_pid >/dev/null || { echo "NOT MOVING: the obstacle watcher is not running"; exit 3; }
    else
      [ "$AMOUNT" -ge 1 ] && [ "$AMOUNT" -le 30 ] || { echo "turns are 1..30 degrees"; exit 2; }
      MOVE="--spin --angle $AMOUNT"; [ "$1" = right ] && MOVE="$MOVE --reverse"
    fi
    U=$(used)
    [ "$(echo "$U >= $BUDGET_S" | bc)" = 1 ] && { echo "NOT MOVING: the $BUDGET_S s motion budget is used up ($U s)"; exit 4; }
    PLACE="--on-floor"; [ "$WHERE" = up ] && PLACE="--wheels-off-floor"
    N=$(( $(wc -l < $D/moves.log) + 1 ))
    $B/kobuki_wheel_test --port /dev/ttyUSB0 $PLACE --closed-loop --speed 0.05 --seconds 5 \
        $MOVE --stop-file $STOP --log $D/move_$N.csv 2>&1 | grep -vE "^listening|^base is talking|^peak PWM|^wrote"
    RC=${PIPESTATUS[0]}
    # Motion time: last log row, minus the 0.5 s of standing still at the end.
    T=$(tail -1 $D/move_$N.csv 2>/dev/null | cut -d, -f1)
    case "$T" in ''|t_s) T=0.5;; esac
    U=$(echo "$U + $T - 0.5" | bc)
    echo "$U" > $D/used_s
    echo "$N $1 $AMOUNT rc=$RC used=$U" >> $D/moves.log
    [ -e $STOP ] && rm -f $ARMED
    echo "rc=$RC; motion used so far: $U of $BUDGET_S s"
    [ "$1" = fwd ] && tail -1 $D/guard.log
    ;;
  *) sed -n '2,13p' "$0"; exit 2;;
esac
