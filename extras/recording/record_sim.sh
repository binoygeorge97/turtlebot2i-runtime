#!/usr/bin/env bash
# Records the pretend robot (telemetry_sim) for a few seconds and checks the
# result. No robot and no camera needed.
#
#   bash extras/recording/record_sim.sh              # 10 seconds
#   SECONDS_TO_RECORD=30 bash extras/recording/record_sim.sh
#   B=/path/to/build bash extras/recording/record_sim.sh
#
# Uses its own topic names (prefix "recsim<pid>"), so it never mixes with a
# real drive program or watcher running on the same computer.
set -u
here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
B="${B:-$repo/build}"
seconds="${SECONDS_TO_RECORD:-10}"
prefix="recsim$$"
out="$(mktemp -d /tmp/tb_record_sim.XXXXXX)"

"$B/telemetry_sim" --prefix "$prefix" --camera-fps 30 --seconds $((seconds + 5)) &
sim=$!
cleanup() {
    kill "$sim" 2>/dev/null
    wait "$sim" 2>/dev/null
    rm -f "/dev/shm/${prefix}_base" "/dev/shm/${prefix}_base_log" "/dev/shm/${prefix}_depth" "/dev/shm/${prefix}_colour"
    [ "${KEEP:-0}" = 1 ] || rm -rf "$out"
}
trap cleanup EXIT
sleep 1

"$B/drive_recorder" --prefix "$prefix" --out "$out" --name sim --seconds "$seconds" "$@" || exit 1
echo
# The check that needs nothing but Python (what runs on the robot) ...
python3 "$repo/python/check_recording.py" "$out/sim"
status=$?
# ... and the fuller one that decodes every picture, where numpy is installed.
if python3 -c "import numpy, PIL" 2>/dev/null; then
    echo
    python3 "$repo/python/tb_recording.py" "$out/sim" || status=1
else
    echo "(numpy or Pillow not installed: skipping the check that decodes the pictures)"
fi
[ "${KEEP:-0}" = 1 ] && echo "kept: $out/sim"
exit $status
