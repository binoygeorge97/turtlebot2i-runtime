#!/bin/bash
# Run the watcher for a few seconds, take one snapshot, stop it. No motion.
W=~/orbbec-openni/guard
cd $W || exit 1
./astra_guard --out $W "$@" > guard.log 2>&1 &
GP=$!
sleep "${SECS:-7}"
kill -USR1 $GP; sleep 0.5
kill -INT $GP; wait $GP
echo "exit=$?"
grep -v "^\[" guard.log | tail -14
cat guard_status.txt 2>/dev/null
ls -l guard_*.p?m 2>/dev/null | awk '{print $5, $9}'
