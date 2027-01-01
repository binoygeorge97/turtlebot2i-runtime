#!/bin/bash
# Drive the robot in short moves. One drive program (kobuki_drive) runs for
# the whole session and keeps the base's connection open; this script starts
# it, asks it for moves, and stops it. Every move still goes through all its
# stops, the obstacle watcher (forward moves) and the stop file.
#
#   drive.sh start            start the obstacle watcher and the drive program
#   drive.sh look             save and convert a picture from the watcher
#   drive.sh fwd CM           forward, at most 20 cm; returns when the move has ended
#   drive.sh go CM            the same, but returns at once: send the next "go" or
#                             "fwd" before it ends and the robot keeps rolling
#   drive.sh line CM [OFFSET_CM]   follow a straight line with LQR: 10 to 200 cm long,
#                             lying OFFSET_CM to the robot's left (negative: right,
#                             at most 20 either way, default 0). Returns when it has
#                             ended, and prints how the sideways error went
#   drive.sh arc RADIUS_CM DEG     follow an arc with LQR, + is to the left
#   drive.sh then line CM | then arc RADIUS_CM DEG    the same, but returns at once:
#                             send the next piece before it ends and it is added on
#   drive.sh pathlog          how the sideways error went on the last path
#   drive.sh lqr [Y_MM HEADING_DEG]   what LQR counts as a large error, for the paths
#                             that follow: sideways 5..500 mm, heading 2..90 degrees.
#                             Smaller is keener. 50 20 is what it starts with. Alone,
#                             it says what they are now. Moves nothing
#   drive.sh follow [lqr | mpc [SWING_DEG [LAG_MS]]]   which controller steers the
#                             paths that follow. mpc plans 6 s ahead with the turn rate
#                             limit in the plan, and keeps the nose within SWING_DEG of
#                             the path's direction (1..80, 40 unless said). LAG_MS tells
#                             the plan how late the robot's turning is (0..600; 260 is
#                             what the floor runs measured; 0, the plan as first driven,
#                             unless said). Same weights as lqr. Alone, it says which it
#                             is now. Moves nothing
#   drive.sh follow nn lqr | follow nn mpc [SWING_DEG [LAG_MS]]   a neural network
#                             trained to answer like that controller steers instead.
#                             It was trained for "lqr 20 20", and the copy of mpc for
#                             a swing of 5..40 degrees: anything else is refused, and
#                             says so. Same stops, same limits. Moves nothing
#   drive.sh follow nn dpc [SWING_DEG]   a neural network trained through a model of
#                             the robot steers (docs/dpc.md). Trained for "lqr 20 20"
#                             and a swing of 5..40 degrees. It takes no lag: allowing
#                             for the lag is part of what it learned. Moves nothing
#   drive.sh left DEG         turn left, at most 30 degrees
#   drive.sh right DEG        turn right, at most 30 degrees
#   drive.sh stop             end the current move now
#   drive.sh status           watcher state, drive program state, lock
#   drive.sh end              stop the drive program and the watcher
#   drive.sh release          ONLY on the operator's word: remove the stop file, arm,
#                             and clear a safety stop
#   drive.sh lock             lock again
#
# Moves need three things: the stop file absent, the "armed" marker present,
# and no safety stop waiting to be cleared. The first two live in /tmp, so
# after a reboot there is no marker and the robot is locked. A press of the
# stop key creates the stop file, and that also drops the marker. Anything
# that stops a move part-way (bumper, cliff, a lifted wheel, a stalled wheel,
# the stop key) keeps the robot locked until "release".
#
# WHERE=up drive.sh start   makes it a wheels-up session (default is the floor).
# The watcher and the drive program are both told, so "end" the session
# before putting the robot down or picking it up, and "start" again.
#
# The watcher only starts if it finds the floor where it has to be for the
# camera's mounting, within 5 cm and 4 degrees (looser on a prop). If the
# camera is re-mounted, measure it and change these two, or give them for one
# session: CAM_TILT=12 drive.sh start
CAM_HEIGHT=${CAM_HEIGHT:-0.34}   # metres from the floor to the Astra's lens
CAM_TILT=${CAM_TILT:-4.4}        # degrees the Astra points below level (re-set 2026-12-24)
# How the watcher decides it cannot see the floor: floor-share (the rule so
# far; stops on the lab's dark carpet with nothing there) or dark-stretch
# (see astra_guard.cpp). Change it only once the operator has agreed.
BLIND_RULE=${BLIND_RULE:-floor-share}
B=~/turtlebot2i-runtime-wip/build
G=~/orbbec-openni/guard
D=~/tools/drive
STOP=/tmp/tb_stop
ARMED=/tmp/tb_armed
[ -e $STOP ] && rm -f $ARMED
PORT=47800       # the watcher tells the drive program here
CMD_PORT=47801   # and the drive program takes requests here
BUDGET_S=${BUDGET_S:-60}   # seconds of motion per start; a 1.2 m path takes 33
mkdir -p $D
PATH_LOG=$(dirname "$0")/path_log.py; [ -f "$PATH_LOG" ] || PATH_LOG=~/tools/path_log.py
watcher_pid() { pgrep -x astra_guard; }
# -o: the oldest one. The stop guard is a child with the same name, and a
# pipe through head would always succeed, running or not.
drive_pid() { pgrep -o -x kobuki_drive; }
ask() { $B/kobuki_drive_cmd --port $CMD_PORT "$@"; }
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
      # On a prop the floor is further from the camera than it can be on the floor.
      PROPPED=; [ "$WHERE" = up ] && PROPPED=--propped
      setsid nohup ./astra_guard --out $G --port $PORT --camera-height $CAM_HEIGHT --camera-tilt-down $CAM_TILT --blind-rule $BLIND_RULE $PROPPED > $D/guard.log 2>&1 < /dev/null &
      sleep 5
    fi
    grep -E -A2 "floor found|watching|CANNOT" $D/guard.log | head -8; tail -1 $D/guard.log
    watcher_pid >/dev/null || { echo "WATCHER DID NOT START"; exit 1; }
    if drive_pid >/dev/null; then echo "drive program already running"; else
      PLACE="--on-floor"; [ "$WHERE" = up ] && PLACE="--wheels-off-floor"
      # Every start's log is kept: the drives are also data for a model of the robot.
      mkdir -p $D/logs; STAMP=$(date +%Y%m%d_%H%M%S)
      [ -s $D/drive.csv ] && mv $D/drive.csv $D/logs/drive_$STAMP.csv
      [ -s $D/drive.log ] && cp $D/drive.log $D/logs/drive_$STAMP.log
      rm -f $D/drive.csv
      setsid nohup $B/kobuki_drive --port /dev/ttyUSB0 $PLACE --clear-port $PORT --cmd-port $CMD_PORT \
          --stop-file $STOP --armed-file $ARMED --budget-s $BUDGET_S --speed 0.05 \
          --follow ${FOLLOW:-lqr} --policy-dir ${POLICY_DIR:-$B/../models} --log $D/drive.csv > $D/drive.log 2>&1 < /dev/null &
      sleep 2.5   # half a second of listening, then time at rest to measure the gyro
    fi
    cat $D/drive.log
    drive_pid >/dev/null || { echo "DRIVE PROGRAM DID NOT START"; exit 1; }
    ask status
    ;;
  look) look ;;
  status)
    watcher_pid >/dev/null && tail -1 $D/guard.log || echo "watcher is not running"
    ask status
    echo "stop file: $([ -e $STOP ] && echo PRESENT || echo absent); $([ -e $ARMED ] && echo ARMED || echo LOCKED)"
    ;;
  stop) ask stop ;;
  end)
    ask quit; sleep 0.5; tail -1 $D/drive.log
    p=$(watcher_pid) && kill -INT $p && echo "watcher stopped" || echo "watcher was not running"
    ;;
  release) rm -f $STOP; touch $ARMED; echo "released and armed"; drive_pid >/dev/null && ask clear ;;
  lock) rm -f $ARMED; touch $STOP; echo "locked" ;;
  then|line|arc)
    WAIT=; [ "$1" = then ] && { WAIT=--no-wait; shift; }
    num() { case "$1" in ''|-|*[!0-9-]*|?*-*) return 1;; esac; }
    m() { echo "scale=3; $1/100" | bc; }
    if [ "$1" = line ]; then
      OFFSET=${3:-0}
      num "$2" && num "$OFFSET" || { echo "give whole numbers: line CM [OFFSET_CM]"; exit 2; }
      [ "$2" -ge 10 ] && [ "$2" -le 200 ] || { echo "a line is 10..200 cm"; exit 2; }
      [ "$OFFSET" -ge -20 ] && [ "$OFFSET" -le 20 ] || { echo "the offset is -20..20 cm"; exit 2; }
      ask --timeout 150 $WAIT line "$(m "$2")" "$(m "$OFFSET")" | tee $D/answer.txt; RC=${PIPESTATUS[0]}
    elif [ "$1" = arc ]; then
      num "$2" && num "$3" || { echo "give whole numbers: arc RADIUS_CM DEG"; exit 2; }
      ask --timeout 150 $WAIT arc "$(m "$2")" "$3" | tee $D/answer.txt; RC=${PIPESTATUS[0]}
    else
      echo "then line CM | then arc RADIUS_CM DEG"; exit 2
    fi
    [ $RC = 3 ] && echo "NOT MOVING: the drive program is not running (drive.sh start)"
    [ -e $STOP ] && rm -f $ARMED
    # A path that ran and ended (not a refusal): how the sideways error went.
    if grep -q "^done\|^stopped" $D/answer.txt; then
      sleep 1   # the log is written once the robot is at rest
      python3 $PATH_LOG $D/drive.csv
      grep "path waiting\|path carries on" $D/drive.log | tail -6
    fi
    exit $RC
    ;;
  pathlog) python3 $PATH_LOG $D/drive.csv --rows ;;
  lqr)
    if [ -z "$2" ]; then ask lqr; exit $?; fi
    case "$2$3" in ''|*[!0-9]*) echo "give whole numbers: lqr Y_MM HEADING_DEG"; exit 2;; esac
    [ -n "$3" ] || { echo "give both: lqr Y_MM HEADING_DEG"; exit 2; }
    ask lqr "$(echo "scale=3; $2/1000" | bc)" "$3"
    ;;
  follow)
    case "$2" in
      '') ask follow ;;
      lqr) [ -z "$3" ] || { echo "follow lqr takes nothing more"; exit 2; }; ask follow lqr ;;
      mpc)
        case "$3$4" in *[!0-9]*) echo "give whole numbers: follow mpc [SWING_DEG [LAG_MS]]"; exit 2;; esac
        if [ -n "$4" ]; then ask follow mpc "$3" "$(echo "scale=3; $4/1000" | bc)"
        else ask follow mpc $3; fi ;;
      nn)
        case "$3" in
          lqr) [ -z "$4" ] || { echo "follow nn lqr takes nothing more"; exit 2; }; ask follow nn lqr ;;
          mpc)
            case "$4$5" in *[!0-9]*) echo "give whole numbers: follow nn mpc [SWING_DEG [LAG_MS]]"; exit 2;; esac
            if [ -n "$5" ]; then ask follow nn mpc "$4" "$(echo "scale=3; $5/1000" | bc)"
            else ask follow nn mpc $4; fi ;;
          dpc)
            case "$4" in *[!0-9]*) echo "give a whole number: follow nn dpc [SWING_DEG]"; exit 2;; esac
            [ -z "$5" ] || { echo "follow nn dpc takes a swing limit and nothing more"; exit 2; }
            ask follow nn dpc $4 ;;
          *) echo "follow nn lqr | follow nn mpc [SWING_DEG [LAG_MS]] | follow nn dpc [SWING_DEG]"; exit 2 ;;
        esac ;;
      *) echo "follow lqr | follow mpc [SWING_DEG [LAG_MS]] | follow nn lqr | follow nn mpc [SWING_DEG [LAG_MS]] | follow nn dpc [SWING_DEG]"; exit 2 ;;
    esac
    ;;
  fwd|go|left|right)
    AMOUNT=$2
    case "$AMOUNT" in ''|*[!0-9]*) echo "give a whole number"; exit 2;; esac
    if [ "$1" = fwd ] || [ "$1" = go ]; then
      [ "$AMOUNT" -ge 1 ] && [ "$AMOUNT" -le 20 ] || { echo "forward is 1..20 cm"; exit 2; }
      WAIT=; [ "$1" = go ] && WAIT=--no-wait
      ask $WAIT fwd "$(echo "scale=3; $AMOUNT/100" | bc)"
    else
      [ "$AMOUNT" -ge 1 ] && [ "$AMOUNT" -le 30 ] || { echo "turns are 1..30 degrees"; exit 2; }
      SIGN=; [ "$1" = right ] && SIGN=-
      ask turn "$SIGN$AMOUNT"
    fi
    RC=$?
    [ $RC = 3 ] && echo "NOT MOVING: the drive program is not running (drive.sh start)"
    [ -e $STOP ] && rm -f $ARMED
    [ "$1" = fwd ] && watcher_pid >/dev/null && tail -1 $D/guard.log
    exit $RC
    ;;
  *) sed -n '2,40p' "$0"; exit 2;;
esac
