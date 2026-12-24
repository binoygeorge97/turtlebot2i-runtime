#!/bin/bash
# Simulated runs only: every run talks to fake_kobuki on a pseudo terminal.
B=${B:-~/turtlebot2i-runtime-wip/build}
run() {  # run "title" "fake options" "tool options"
  echo; echo "=== $1 ==="
  $B/fake_kobuki --quiet $2 > /tmp/fake.out 2>&1 &
  FP=$!
  sleep 0.5
  PTS=$(grep -o '/dev/pts/[0-9]*' /tmp/fake.out)
  case "$PTS" in /dev/pts/*) ;; *) echo "no pty"; kill $FP; return;; esac
  $B/kobuki_wheel_test --port $PTS $3 2>&1 | grep -v '^listening'
  echo "exit code ${PIPESTATUS[0]}"
  sleep 0.3
  kill -INT $FP; wait $FP 2>/dev/null
  tail -1 /tmp/fake.out
}
run "1 open loop, wheels up, 0.05 x 4 s"      "--wheels-up" "--wheels-off-floor --speed 0.05 --seconds 4"
run "2 corrected, wheels up, 0.05 x 4 s"      "--wheels-up" "--wheels-off-floor --closed-loop --speed 0.05 --seconds 4 --log /tmp/cl.csv"
run "3 corrected, floor (bigger shortfall)"   "--shortfall 0.046" "--on-floor --closed-loop --speed 0.05 --seconds 4"
run "4 corrected spin, floor"                 "--shortfall 0.046" "--on-floor --closed-loop --spin --speed 0.05 --seconds 3"
run "5 corrected reverse, floor"              "--shortfall 0.046" "--on-floor --closed-loop --reverse --speed 0.05 --seconds 3"
run "6 left wheel jams mid-run"               "--jam-at 4.0" "--on-floor --closed-loop --speed 0.05 --seconds 5"
run "7 encoders stop counting mid-run"        "--freeze-encoders-at 4.0" "--on-floor --closed-loop --speed 0.05 --seconds 5"
run "8 bumper mid-run"                        "--bump-at 4.0" "--on-floor --closed-loop --speed 0.05 --seconds 5"
run "9 no raw gyro in the stream"             "--no-gyro" "--on-floor --closed-loop --speed 0.05 --seconds 3"
run "10 speed above the cap is refused"       "" "--on-floor --closed-loop --speed 0.12 --seconds 3"
run "11 corrected at the cap itself, floor"   "--shortfall 0.046" "--on-floor --closed-loop --speed 0.10 --seconds 4"

echo; echo "=== 12 kill -9 during a corrected run ==="
$B/fake_kobuki --shortfall 0.046 > /tmp/fake.out 2>&1 &
FP=$!
sleep 0.5
PTS=$(grep -o '/dev/pts/[0-9]*' /tmp/fake.out)
$B/kobuki_wheel_test --port $PTS --on-floor --closed-loop --speed 0.05 --seconds 5 > /tmp/tool.out 2>&1 &
TP=$!
sleep 3.5
kill -9 $TP
sleep 1.0
echo "last commands the simulated base received:"
grep '^cmd' /tmp/fake.out | tail -3
kill -INT $FP; wait $FP 2>/dev/null
tail -1 /tmp/fake.out
echo "leftover processes: $(pgrep -c -f 'kobuki_wheel_test|fake_kobuki')"
echo; echo "=== log sample from run 2 ==="
head -1 /tmp/cl.csv; sed -n '30p;60p;100p;150p;195p' /tmp/cl.csv
