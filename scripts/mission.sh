#!/bin/bash
set -uo pipefail
set -m

SCENARIO=t2_baseline
GUI=false
RECORD=false
NAME=
for arg in "$@"; do
  case "$arg" in
    --gui) GUI=true ;;
    --record) GUI=true; RECORD=true ;;
    --name=*) NAME=${arg#--name=} ;;
    *) SCENARIO=$arg ;;
  esac
done

OUT=/tmp/run
RESULT=results/${NAME:-$SCENARIO}
mkdir -p "$OUT"

if $GUI; then
  export DISPLAY=:1
  Xvfb :1 -screen 0 1920x1080x24 >/dev/null 2>&1 &
  sleep 1
  openbox >/dev/null 2>&1 &
  x11vnc -display :1 -forever -shared -nopw -quiet >/dev/null 2>&1 &
  websockify --web /usr/share/novnc 6080 localhost:5900 >/dev/null 2>&1 &
  scripts/arrange_windows.sh &
fi

ros2 launch uav_nav_bringup bringup.launch.py \
  scenario:="$SCENARIO" gui:=$GUI output_dir:="$OUT" > >(tee "$OUT/console.log") 2>&1 &
LAUNCH=$!
trap 'kill -INT $LAUNCH 2>/dev/null' INT TERM

if $RECORD; then
  ffmpeg -y -loglevel error -f x11grab -framerate 15 -video_size 1920x1080 -i :1 \
    -c:v libx264 -preset veryfast -crf 24 -pix_fmt yuv420p "$OUT/video.mp4" </dev/null &
  FFMPEG=$!
fi

while kill -0 $LAUNCH 2>/dev/null && [ ! -f "$OUT/summary.json" ]; do sleep 1; done
sleep 4
if $RECORD; then kill -INT $FFMPEG; wait $FFMPEG; fi
kill -INT $LAUNCH 2>/dev/null
wait $LAUNCH

mkdir -p "$RESULT"
cp -f "$OUT"/* "$RESULT"/
grep -q '"success": true' "$OUT/summary.json" 2>/dev/null
