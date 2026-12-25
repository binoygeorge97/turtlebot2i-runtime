#!/bin/bash
# Keyboard driving on the robot: starts and stops the teleop server beside a
# drive program that drive.sh has already started. See docs/teleop.md.
#
#   teleop.sh start           start it, reachable from this machine only (SSH tunnel)
#   LAN=1 teleop.sh start     start it open to the network (still needs the key)
#   teleop.sh status          is it running, and the address to open
#   teleop.sh end             stop it
#
# The server makes a new key at every start and prints the address to open,
# with the key in it. It passes requests on to the drive program and nothing
# else: the robot still has to be released with "drive.sh release", and every
# stop of the drive program stays in force.
#
# Paths and ports are the same as in extras/astra_drive/drive.sh.
B=~/turtlebot2i-runtime-wip/build
WWW=~/turtlebot2i-runtime-wip/teleop
D=~/tools/drive
STOP=/tmp/tb_stop
CMD_PORT=47801      # where the drive program takes requests
PORT=8090           # where the page is served
VIEWER_PORT=8080    # where the viewer bridge serves the camera picture
SPEED=0.05          # forward speed at full key, m/s. Ask before raising it.
mkdir -p $D
pid() { pgrep -o -x teleop_server; }
case "$1" in
  start)
    if pid >/dev/null; then echo "teleop server already running"; else
      pgrep -o -x kobuki_drive >/dev/null || echo "note: the drive program is not running yet (drive.sh start)"
      OPEN=; [ -n "$LAN" ] && OPEN=--lan
      setsid nohup $B/teleop_server --port $PORT --www $WWW --cmd-port $CMD_PORT --stop-file $STOP \
          --viewer-port $VIEWER_PORT --speed $SPEED $OPEN > $D/teleop.log 2>&1 < /dev/null &
      sleep 0.5
    fi
    pid >/dev/null || { echo "TELEOP SERVER DID NOT START"; cat $D/teleop.log; exit 1; }
    head -8 $D/teleop.log
    ;;
  status)
    if pid >/dev/null; then head -8 $D/teleop.log; echo "last lines:"; tail -3 $D/teleop.log
    else echo "teleop server is not running"; fi
    ;;
  end)
    p=$(pid) && kill -INT $p && echo "teleop server stopped" || echo "teleop server was not running"
    ;;
  *) sed -n '2,15p' "$0"; exit 2 ;;
esac
