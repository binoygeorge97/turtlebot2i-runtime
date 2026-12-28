#!/bin/bash
# Simulated runs only: the identification drives (ident_drive.py) played to
# kobuki_drive against fake_kobuki and a fake obstacle watcher. No robot and
# no camera; it never opens the real port, so it can run on the robot's
# computer too.
#
#   ident_sim.sh            every drive once, then what stops one
#   ident_sim.sh drives     just the drives (speeds turns sweep random spins starts)
#   ident_sim.sh stops      just: something ahead, the watcher gone, a bumper, the budget,
#                           and this program killed mid-drive
#   ident_sim.sh keep DIR   the drives, and their logs copied to DIR for fitting a model
#
# B = the runtime's build folder (default: the robot's layout).
B=${B:-~/turtlebot2i-runtime-wip/build}
HERE=$(cd "$(dirname "$0")" && pwd)
W=$(mktemp -d /tmp/ident_sim.XXXXXX)
CP=47994   # watcher port
DP=47993   # command port
# The floor as measured: big shortfall, right wheel covers 2% more ground,
# left wheel slower to start, a turn loses a tenth to scrub, and turning
# answers a quarter of a second late.
FLOOR="--shortfall 0.046 --right-scale 1.02 --left-lag 0.004 --turn-scrub 0.10 --floor-lag"

world() {  # world "fake options" "watcher options" "drive options"
  rm -f $W/stop $W/armed; touch $W/armed
  $B/fake_kobuki --quiet $1 > $W/fake.out 2>&1 & FP=$!
  python3 $HERE/../astra_drive/fake_watcher.py $CP $2 & WP=$!
  sleep 0.4
  PTS=$(grep -o '/dev/pts/[0-9]*' $W/fake.out)
  $B/kobuki_drive --port $PTS --on-floor --clear-port $CP --cmd-port $DP \
      --stop-file $W/stop --armed-file $W/armed --speed 0.05 $3 > $W/drive.out 2>&1 & DR=$!
  sleep 2.2   # 0.5 s listening, then long enough at rest to measure the gyro
}
play() { echo "> ident_drive.py run $*"; python3 $HERE/ident_drive.py run "$@" --port $DP | sed 's/^/  /'; }
truth() { kill -USR1 $FP; sleep 0.1; echo "  $(grep '^truth' $W/fake.out | tail -1)"; }
end() {
  $B/kobuki_drive_cmd --port $DP quit > /dev/null; sleep 0.3
  kill $DR 2>/dev/null; kill $WP 2>/dev/null
  kill -INT $FP; wait 2>/dev/null
  echo "  drive program: $(tail -1 $W/drive.out)"
}
title() { echo; echo "=== $* ==="; }

drives() {  # drives [DIR to keep the logs in]
  for d in speeds turns sweep "random --seed 1" "random --seed 2" spins starts; do
    title "drive: $d"
    name=$(echo $d | tr -d ' -')
    world "$FLOOR" "" "--budget-s 60 --log $W/$name.csv"
    play $d; truth
    end
    python3 - $W/$name.csv <<'PY'
import csv, sys
rows = [r for r in csv.DictReader(open(sys.argv[1])) if r["kind"] == "m"]
moves = sorted(set(r["move"] for r in rows))
v = [float(r["v_target_mm_s"]) for r in rows]
w = [float(r["w_target_deg_s"]) for r in rows]
left = [float(r["left_mm_s"]) for r in rows]
right = [float(r["right_mm_s"]) for r in rows]
print("  log: %d rows steered by request in %d session(s); commanded speed %.1f..%.1f mm/s, turn rate %+.1f..%+.1f deg/s; "
      "wheels reached %.1f and %.1f mm/s at most" % (len(rows), len(moves), min(v), max(v), min(w), max(w), max(left), max(right)))
PY
    [ -n "$1" ] && { mkdir -p "$1"; cp $W/$name.csv "$1/sim_$name.csv"; }
  done
}

stops() {
  title "stops a: something appears ahead 5 s into a drive (ends early, does not lock)"
  world "$FLOOR" "--block-at 7.5" ""; play speeds; truth; end
  title "stops b: the watcher goes silent 5 s into a drive"
  world "$FLOOR" "--silent-at 7.5" ""; play turns; truth; end
  title "stops c: bumper 5 s into a drive (locks; the next drive is refused)"
  world "$FLOOR --bump-at 7.5" "" ""; play random --seed 3; play speeds; end
  title "stops d: the motion budget (10 s here) runs out during a drive"
  world "$FLOOR" "" "--budget-s 10"; play sweep; truth; end
  title "stops e: this program is killed mid-drive; the wheels stop by themselves"
  world "$FLOOR" "" ""
  python3 $HERE/ident_drive.py run speeds --port $DP > /dev/null & IP=$!
  sleep 4; kill -9 $IP; wait $IP 2>/dev/null
  sleep 1; echo "  one second after the kill:"; truth
  sleep 1.5; echo "  and 1.5 s later (the same place = stopped):"; truth
  end
}

case "$1" in
  '') drives; stops ;;
  drives) drives ;;
  stops) stops ;;
  keep) [ -n "$2" ] || { echo "keep DIR"; exit 2; }; drives "$2" ;;
  *) sed -n '2,12p' "$0"; exit 2 ;;
esac
sleep 0.3
echo; echo "leftover processes: $(ps -eo stat=,args= | grep -E 'kobuki_drive|fake_kobuki|fake_watcher|ident_drive' | grep -vcE '^Z|grep')"
rm -rf $W
