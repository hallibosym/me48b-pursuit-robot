#!/usr/bin/env bash
# Record a screen video of one full mission (Gazebo GUI left, RViz right) without touching the desktop:
# everything runs inside a nested X server (Xephyr) that ffmpeg grabs.
#   docs/media/record_demo.sh [seed] [person_start] [seconds]
set -e
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
SEED=${1:-3}
START=${2:-}
SECS=${3:-200}
DISP=:5
OUT="$REPO/docs/media"
LOG="$OUT/demo_run"
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
export ROS_DOMAIN_ID=77 GZ_PARTITION=demo_rec

Xephyr $DISP -screen 1920x1080 -ac -br -noreset +iglx > /tmp/xephyr_demo.log 2>&1 &
XPID=$!
sleep 2
rm -rf "$LOG"
ARGS=(gui:=true rviz:=true gui_config:="$OUT/demo_gui.config" rviz_geometry:=960x1080+960+0
      fire:=true seed:="$SEED" log_dir:="$LOG" duration:=$SECS mission_timeout:=$SECS)
[ -n "$START" ] && ARGS+=(person_start:="$START")
DISPLAY=$DISP setsid ros2 launch pursuit_bringup demo.launch.py "${ARGS[@]}" > /tmp/demo_launch.log 2>&1 &
LPID=$!
sleep 25                                   # let Gazebo, Nav2 and RViz come up before recording
ffmpeg -y -loglevel error -f x11grab -video_size 1920x1080 -framerate 15 -i $DISP \
       -c:v libx264 -preset veryfast -crf 26 -pix_fmt yuv420p -t "$SECS" "$OUT/demo_raw.mp4" &
FPID=$!
# stop as soon as the mission is over (DONE written by run_logger), or after SECS
for _ in $(seq 1 "$SECS"); do
  [ -f "$LOG/DONE" ] && sleep 4 && break
  sleep 1
done
kill -INT $FPID 2>/dev/null || true; wait $FPID 2>/dev/null || true
kill -INT -- -$LPID 2>/dev/null || true; sleep 5; kill -9 -- -$LPID 2>/dev/null || true
for p in /proc/[0-9]*; do                  # leftovers of this partition only
  grep -qz "^GZ_PARTITION=demo_rec$" "$p/environ" 2>/dev/null && kill -9 "${p#/proc/}" 2>/dev/null
done; true
kill $XPID 2>/dev/null || true
echo "raw video: $OUT/demo_raw.mp4"
