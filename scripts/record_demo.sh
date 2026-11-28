#!/usr/bin/env bash
# Record the demonstration video: one autonomous mission with live RViz and an obstacle dropped
# onto leg 2, captured from the RViz window only (by X window id; nothing else on the screen).
#
# Usage: scripts/record_demo.sh [out.mp4]   (needs an X display; DISPLAY defaults to :0)
# Output: results/demo/courier_demo.mp4 (4x real time) and the trial in data/raw/demo/.
set -o pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:-$REPO_DIR/results/demo/courier_demo.mp4}"
FRAMES="$(mktemp -d)"
LOG="${TMPDIR:-/tmp}/demo_mission.log"
export DISPLAY="${DISPLAY:-:0}" QT_QPA_PLATFORM=xcb GZ_PARTITION=courier_demo ROS_DOMAIN_ID=31
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
cd "$REPO_DIR"
mkdir -p "$(dirname "$OUT")" data/raw/demo
rm -f data/raw/demo/*

setsid gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf > /dev/null 2>&1 &
GZ=$!
( until grep -aq 'goal 1: (8' "$LOG" 2>/dev/null; do sleep 0.5; done
  python3 scripts/spawn_obstacles.py --set route_block > /dev/null ) &
SPAWNER=$!
rm -f "$LOG"
setsid ros2 launch courier_bringup mission.launch.py rviz:=true trial_id:=demo config_id:=demo \
    log_dir:="$REPO_DIR/data/raw/demo" obstacles:=late:route_block > "$LOG" 2>&1 &
LAUNCH=$!
trap 'kill -INT -- -$LAUNCH -$GZ 2>/dev/null; kill $SPAWNER 2>/dev/null; sleep 3; kill -KILL -- -$LAUNCH -$GZ 2>/dev/null; rm -rf "$FRAMES"' EXIT

# Find the RViz main window (class rviz2, the one with the config name in its title).
for _ in $(seq 120); do
  WIN=$(xwininfo -root -tree 2>/dev/null | awk '/nav.rviz.* - RViz": \("rviz2"/ {print $1; exit}')
  [ -n "$WIN" ] && break
  sleep 1
done
[ -z "$WIN" ] && { echo "RViz window not found" >&2; exit 1; }
echo "recording RViz window $WIN"

i=0
t0=$(date +%s.%N)
while kill -0 "$LAUNCH" 2>/dev/null && ! grep -aq "trial demo finished" "$LOG"; do
  f=$(printf '%s/f%05d.png' "$FRAMES" "$i")
  if import -window "$WIN" "$f" 2>/dev/null; then
    goals=$(grep -ac "SUCCEEDED true distance" "$LOG")
    python3 - "$f" "$(echo "$(date +%s.%N) - $t0" | bc)" "$goals" <<'PY'
import sys
from PIL import Image, ImageDraw
path, t, goals = sys.argv[1], float(sys.argv[2]), sys.argv[3]
im = Image.open(path).convert('RGB')
d = ImageDraw.Draw(im)
text = f'Autonomous Courier - t = {t:5.0f} s (wall) - goals reached: {goals}/6 - video 4x speed'
d.rectangle([0, im.height - 28, im.width, im.height], fill=(0, 0, 0))
d.text((10, im.height - 22), text, fill=(255, 255, 255))
im.save(path)
PY
    i=$((i + 1))
  fi
  sleep 0.5
done
elapsed=$(echo "$(date +%s.%N) - $t0" | bc)
sleep 2
grep -a "trial demo finished" "$LOG"
# Playback rate = 4 x the achieved capture rate, so the video really runs at 4x real time.
FPS=$(echo "scale=3; 4 * $i / $elapsed" | bc)
ffmpeg -y -loglevel error -framerate "$FPS" -i "$FRAMES/f%05d.png" -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" \
    -c:v libx264 -pix_fmt yuv420p "$OUT"
echo "wrote $OUT ($i frames over ${elapsed} s, played at ${FPS} fps = 4x)"
