#!/bin/bash
# Simulated runs only (fake_kobuki on a pseudo terminal, fake obstacle watcher).
B=${B:-~/turtlebot2i-runtime-wip/build}
HERE=$(cd "$(dirname "$0")" && pwd)
rm -f /tmp/tb_stop_sim
run() {  # title, watcher args ("none" = no watcher), tool options, [seconds after which to create the stop file]
  echo; echo "=== $1 ==="
  $B/fake_kobuki --quiet --shortfall 0.046 > /tmp/fake.out 2>&1 &
  FP=$!
  WP=
  if [ "$2" != "none" ]; then python3 $HERE/fake_watcher.py 47999 $2 & WP=$!; fi
  sleep 0.5
  PTS=$(grep -o '/dev/pts/[0-9]*' /tmp/fake.out)
  if [ -n "$4" ]; then (sleep $4; touch /tmp/tb_stop_sim) & fi
  $B/kobuki_wheel_test --port $PTS --on-floor --closed-loop $3 2>&1 | grep -E "wheel test:|not moving|refusing|asked for|encoder heading|left wheel|right wheel"
  echo "exit code ${PIPESTATUS[0]}"
  sleep 0.3
  [ -n "$WP" ] && kill $WP
  kill -INT $FP; wait 2>/dev/null
  tail -1 /tmp/fake.out
  [ -n "$4" ] && rm -f /tmp/tb_stop_sim
}
run "a forward 0.10 m then stop"            none "--speed 0.05 --seconds 5 --distance 0.10"
run "b forward 0.20 m"                      none "--speed 0.05 --seconds 5 --distance 0.20"
run "c distance too far for the time"       none "--speed 0.05 --seconds 3 --distance 0.50"
run "d turn left 30 deg"                    none "--speed 0.05 --seconds 5 --spin --angle 30"
run "e turn right 30 deg"                   none "--speed 0.05 --seconds 5 --spin --reverse --angle 30"
run "f watcher required but absent"         none "--speed 0.05 --seconds 5 --distance 0.20 --clear-port 47999"
run "g watcher says clear all the way"      ""   "--speed 0.05 --seconds 5 --distance 0.20 --clear-port 47999"
run "h obstacle appears mid-move"           "--block-at 3.5" "--speed 0.05 --seconds 5 --distance 0.20 --clear-port 47999"
run "i watcher goes silent mid-move"        "--silent-at 3.5" "--speed 0.05 --seconds 5 --distance 0.20 --clear-port 47999"
run "j blocked before the move starts"      "--block-at 0" "--speed 0.05 --seconds 5 --distance 0.20 --clear-port 47999"
run "k reverse with watcher is refused"     ""   "--speed 0.05 --seconds 3 --reverse --clear-port 47999"
run "l spin does not need the watcher"      none "--speed 0.05 --seconds 5 --spin --angle 20 --clear-port 47999"
run "m stop file appears mid-move"          none "--speed 0.05 --seconds 5 --distance 0.20 --stop-file /tmp/tb_stop_sim" 3.5
touch /tmp/tb_stop_sim
run "n stop file already there"             none "--speed 0.05 --seconds 5 --distance 0.20 --stop-file /tmp/tb_stop_sim"
rm -f /tmp/tb_stop_sim
echo "leftover processes: $(pgrep -c -f 'kobuki_wheel_test|fake_kobuki|fake_watcher')"
