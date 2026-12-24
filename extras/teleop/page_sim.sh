#!/bin/bash
# Simulated runs only: the keyboard page in a headless browser, the teleop
# server, kobuki_drive, fake_kobuki and a fake obstacle watcher. No robot, no
# camera. Needs Node with Playwright (a development machine, not the robot).
#
#   page_sim.sh             all scenarios
#   page_sim.sh keys        just the one named (keys, stops, guards, blocked, bumper)
#
# B = the runtime's build folder (default: build/ in this repository).
# SHOT=file.png saves a picture of the page while it drives (scenario "keys").
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
B=${B:-$ROOT/build}
W=$(mktemp -d /tmp/page_sim.XXXXXX)
CP=47898; DP=47897; TP=8097
KEY=simkey123456
FLOOR="--shortfall 0.046 --right-scale 1.02 --left-lag 0.004 --turn-scrub 0.10"
FAILED=0

run() {  # run NAME "fake options" "watcher options"
  echo; echo "=== $1 ==="
  rm -f $W/stop; touch $W/armed
  $B/fake_kobuki --quiet $FLOOR $2 > $W/fake.out 2>&1 & FP=$!
  python3 $ROOT/extras/astra_drive/fake_watcher.py $CP $3 & WP=$!
  sleep 0.4
  PTS=$(grep -o '/dev/pts/[0-9]*' $W/fake.out)
  $B/kobuki_drive --port $PTS --on-floor --clear-port $CP --cmd-port $DP \
      --stop-file $W/stop --armed-file $W/armed --budget-s 120 > $W/drive.out 2>&1 & DR=$!
  $B/teleop_server --port $TP --www $ROOT/teleop --cmd-port $DP --stop-file $W/stop \
      --key $KEY --viewer-port ${VIEWER_PORT:-0} > $W/teleop.out 2>&1 & TS=$!
  sleep 2.2   # 0.5 s listening, then long enough at rest to measure the gyro
  TELEOP_URL=http://127.0.0.1:$TP/ TELEOP_KEY=$KEY FAKE_PID=$FP FAKE_OUT=$W/fake.out \
    STOP_FILE=$W/stop ARMED_FILE=$W/armed TELEOP_PID=$TS node $HERE/page_test.js $1 || FAILED=1
  kill -CONT $TS 2>/dev/null
  # Processor time the teleop server used, from /proc (user + system, in 1/100 s).
  USED=$(awk '{print ($14 + $15) / 100}' /proc/$TS/stat 2>/dev/null); RAN=$(ps -o etimes= -p $TS 2>/dev/null)
  kill -INT $TS 2>/dev/null
  $B/kobuki_drive_cmd --port $DP quit > /dev/null; sleep 0.3
  kill $DR $WP 2>/dev/null; kill -INT $FP; wait 2>/dev/null
  echo "  drive program said:"; grep -E "^(stopped|done|move)" $W/drive.out | sed 's/^/    /'
  echo "  teleop server used ${USED:-?} s of processor in ${RAN:-?} s"
  echo "  teleop server said:"; grep -vE "^(teleop server on|full keys|listening|  ssh|then open)" $W/teleop.out | sed 's/^/    /'
}

case "$1" in
  ''|keys|stops|guards|blocked|bumper) ;;
  *) sed -n '2,10p' "$0"; exit 2 ;;
esac
want() { [ -z "$1" ] || [ "$1" = "$2" ]; }
want "$1" keys    && run keys "" ""
want "$1" stops   && run stops "" ""
want "$1" guards  && run guards "" ""
want "$1" blocked && run blocked "" "--block-at 9"
want "$1" bumper  && run bumper "--bump-at 9" ""
sleep 0.3
echo; echo "leftover processes: $(ps -eo stat=,args= | grep -E 'kobuki_drive|fake_kobuki|fake_watcher|teleop_server' | grep -vcE '^Z|grep')"
rm -rf $W
[ $FAILED = 0 ] && echo "ALL PASSED" || { echo "SOMETHING FAILED"; exit 1; }
