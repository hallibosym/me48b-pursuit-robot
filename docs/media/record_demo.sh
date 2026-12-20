#!/usr/bin/env bash
# Record a screen video of one full mission (Gazebo GUI left, RViz right) without touching the desktop:
# everything runs inside two nested X servers (Xephyr) that ffmpeg grabs and puts side by side.
#   docs/media/record_demo.sh [seed] [person_start] [seconds] [fire true|false] [output name]
set -e
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
SEED=${1:-3}
START=${2:-}
SECS=${3:-200}
FIRE=${4:-true}
NAME=${5:-demo_raw}
OUT="$REPO/docs/media"
LOG="$OUT/demo_run"
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"
export ROS_DOMAIN_ID=77 GZ_PARTITION=demo_rec

# two nested X servers side by side: Gazebo GUI on :5, RViz on :6 (no window manager needed)
Xephyr :5 -screen 740x1080 -ac -br -noreset +iglx -title gazebo > /tmp/xephyr_demo5.log 2>&1 &
XPID=$!
Xephyr :6 -screen 1180x1080 -ac -br -noreset +iglx -title rviz > /tmp/xephyr_demo6.log 2>&1 &
XPID2=$!
sleep 2
ffmpeg -y -loglevel error -f x11grab -video_size 740x1080 -framerate 15 -i :5 -c:v libx264 -preset veryfast \
       -crf 24 -pix_fmt yuv420p -t "$SECS" "$OUT/rec_gz.mp4" &
F1=$!
ffmpeg -y -loglevel error -f x11grab -video_size 1180x1080 -framerate 15 -i :6 -c:v libx264 -preset veryfast \
       -crf 24 -pix_fmt yuv420p -t "$SECS" "$OUT/rec_rviz.mp4" &
F2=$!
rm -rf "$LOG"
ARGS=(gui:=true rviz:=true gui_config:="$OUT/demo_gui.config" rviz_config:="$OUT/demo.rviz" rviz_display:=:6
      fire:=$FIRE seed:="$SEED" log_dir:="$LOG" duration:=$SECS mission_timeout:=$SECS)
[ -n "$START" ] && ARGS+=(person_start:="$START")
DISPLAY=:5 setsid ros2 launch pursuit_bringup demo.launch.py "${ARGS[@]}" > /tmp/demo_launch.log 2>&1 &
LPID=$!
# stop as soon as the mission is over (DONE written by run_logger), or after SECS
for _ in $(seq 1 "$SECS"); do
  [ -f "$LOG/DONE" ] && sleep 4 && break
  sleep 1
done
kill -INT $F1 $F2 2>/dev/null || true; wait $F1 $F2 2>/dev/null || true
kill -INT -- -$LPID 2>/dev/null || true; sleep 5; kill -9 -- -$LPID 2>/dev/null || true
for p in /proc/[0-9]*; do                  # leftovers of this partition only
  grep -qz "^GZ_PARTITION=demo_rec$" "$p/environ" 2>/dev/null && kill -9 "${p#/proc/}" 2>/dev/null
done; true
kill $XPID $XPID2 2>/dev/null || true
ffmpeg -y -loglevel error -i "$OUT/rec_gz.mp4" -i "$OUT/rec_rviz.mp4" -filter_complex hstack=inputs=2 \
       -c:v libx264 -preset veryfast -crf 24 -pix_fmt yuv420p "$OUT/$NAME.mp4"
rm -f "$OUT/rec_gz.mp4" "$OUT/rec_rviz.mp4"
echo "raw video: $OUT/$NAME.mp4"
