#!/usr/bin/env bash
# Supervisor: stream INPUT to the N64 forever; restarts stream.py whenever it exits (USB error, ffmpeg end, crash).
# Usage: run.sh INPUT [stream.py options]   e.g. run.sh ~/Movies/clip.mp4 --loop    (Ctrl-C twice to stop)
# The ROM (sc64stream.z64) must be running: sc64up.py sc64stream.z64 --port usb245 (or sc64deployer upload in FT1248 mode), then Reset on the console.
HERE=$(cd "$(dirname "$0")" && pwd)
PY=${PY:-python3}
trap 'exit 0' INT
while true; do
    "$PY" -u "$HERE/stream.py" "$@"
    rc=$?
    [ $rc -eq 3 ] && { echo "run.sh: the N64 can't show this mode (no Expansion Pak): not restarting" >&2; exit 3; }
    echo "run.sh: stream.py exited ($rc), restarting in 2 s" >&2
    sleep 2
done
