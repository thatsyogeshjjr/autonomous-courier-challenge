#!/usr/bin/env bash
# Record a ground-up demo: clone, build, launch the simulator with RViz, run the 6-goal mission,
# drop an obstacle onto the route, and show the trial result.
#
# Everything runs inside a sandbox desktop: a nested Xephyr X server, shown as one window on the
# host desktop, with no window manager. Closing that window aborts the recording and stops the
# simulator. Commands are typed into an xterm (tmux, two panes). Only the xterm and the RViz
# window are captured, by X window id (scripts/demo_window_recorder.py).
#
# Usage: scripts/record_demo_full.sh [out.mp4] [work_dir]   (needs Xephyr, xterm, tmux, ffmpeg)
# Output: results/demo/courier_demo_full.mp4 and the trial in data/raw/demo_full/.
set -o pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:-$REPO_DIR/results/demo/courier_demo_full.mp4}"
WORK="${2:-$(mktemp -d)}"
STATE="$WORK/.recorder"
SANDBOX_DISPLAY="${SANDBOX_DISPLAY:-:97}"
TITLE="courier-demo-terminal"
SOCK="courierdemo"
mkdir -p "$(dirname "$OUT")"
rm -rf "$WORK/courier" "$STATE" && mkdir -p "$STATE"

cat > "$STATE/bashrc" <<EOF
export PS1='\[\e[1;32m\]demo\[\e[0m\]:\[\e[1;34m\]\W\[\e[0m\]\$ '
export HISTFILE=/dev/null GZ_PARTITION=courier_demo_full ROS_DOMAIN_ID=32 QT_QPA_PLATFORM=xcb
export RCUTILS_COLORIZED_OUTPUT=1
cd "$WORK"
EOF
cat > "$STATE/tmux.conf" <<'EOF'
set -g status off
set -g history-limit 50000
set -g default-terminal "xterm-256color"
set -g pane-border-style fg=colour240
set -g pane-active-border-style fg=colour70
EOF

phase() { echo "$1|$2" > "$STATE/phase"; }
tm() { tmux -L "$SOCK" "$@"; }
die() { echo "ABORT: $*" >&2; touch "$STATE/abort"; exit 1; }
# Type a command visibly, character by character, then press Enter.
type_cmd() {
  local pane="$1" text="$2" i
  for ((i = 0; i < ${#text}; i++)); do
    tm send-keys -t "$pane" -l "${text:i:1}" || die "terminal is gone"
    sleep 0.035
  done
  sleep 0.4
  tm send-keys -t "$pane" Enter
}
# Wait until the pane's foreground program is the shell again (independent of screen contents,
# so `clear` cannot confuse it).
wait_idle() {
  local pane="$1" limit="${2:-600}" t=0
  sleep 0.6
  until [ "$(tm display -p -t "$pane" '#{pane_current_command}' 2>/dev/null)" = bash ]; do
    sleep 0.3; t=$((t + 1))
    [ $t -gt $((limit * 10 / 3)) ] && die "command in $pane did not finish within ${limit} s"
  done
}
run_cmd() { type_cmd "$1" "$2"; wait_idle "$1"; sleep "${3:-1.5}"; }
wait_log() {
  local t=0
  until grep -aq "$1" "$STATE/pane0.log" 2>/dev/null; do
    sleep 0.5; t=$((t + 1))
    [ $t -gt $(( ${2:-600} * 2 )) ] && die "'$1' not seen within ${2:-600} s"
  done
}

cleanup() {
  touch "$STATE/stop"
  [ -n "$RECORDER" ] && wait "$RECORDER" 2>/dev/null
  tm kill-server 2>/dev/null
  sleep 2
  pkill -f "$WORK/courier/" 2>/dev/null
  kill "$WATCHDOG" "$XEPHYR" 2>/dev/null
}
trap cleanup EXIT
trap 'die "interrupted"' INT TERM

# Sandbox desktop. Closing its window ends the run (the watchdog signals this script).
Xephyr "$SANDBOX_DISPLAY" -screen 1840x960 -title "Courier demo sandbox (close to stop)" \
  -ac -br -noreset > "$STATE/xephyr.log" 2>&1 &
XEPHYR=$!
export DISPLAY="$SANDBOX_DISPLAY"
for _ in $(seq 20); do xwininfo -root > /dev/null 2>&1 && break; sleep 0.5; done
xwininfo -root > /dev/null 2>&1 || die "Xephyr did not start (see $STATE/xephyr.log)"
( while kill -0 "$XEPHYR" 2>/dev/null; do sleep 1; done
  [ -e "$STATE/stop" ] || kill -TERM $$ ) &
WATCHDOG=$!

phase 1 "Starting"
tm -f "$STATE/tmux.conf" new-session -d -s demo -x 88 -y 60 "bash --rcfile $STATE/bashrc -i"
tm pipe-pane -t demo:0.0 "cat >> $STATE/pane0.log"
xterm -T "$TITLE" -geometry 88x60+0+0 -fa 'DejaVu Sans Mono' -fs 12 -bg '#1c1c1c' -fg '#e0e0e0' \
  -e tmux -L "$SOCK" attach -t demo &
sleep 2
python3 "$REPO_DIR/scripts/demo_window_recorder.py" "$STATE" "$TITLE" "$OUT" &
RECORDER=$!
sleep 2

P0=demo:0.0
phase 1 "Ground-up run: clone, build, launch, mission"
run_cmd $P0 "# Autonomous Courier Challenge: from a clean clone to a full mission" 0.5
run_cmd $P0 "source /opt/ros/jazzy/setup.bash" 0.5
run_cmd $P0 "git clone ~/dev/autonomous-courier-challenge courier && cd courier"
# Layout only (not shown): place RViz right of the terminal (88 cols at 12 pt = 708 px wide) in the sandbox, since there is
# no window manager to keep windows from overlapping.
sed -i 's/^Window Geometry:$/Window Geometry:\n  X: 720\n  Y: 0/; s/^  Width: 1400$/  Width: 1120/; s/^  Height: 900$/  Height: 960/' \
  "$WORK/courier/ros2_ws/src/courier_bringup/config/nav.rviz"
run_cmd $P0 "git log --oneline -3" 2
phase 1 "Build the courier_bringup package"
type_cmd $P0 "cd ros2_ws && colcon build --symlink-install && cd .."
phase 6 "Build the courier_bringup package"
wait_idle $P0 900
phase 1 "Build the courier_bringup package"
sleep 2
run_cmd $P0 "source ros2_ws/install/setup.bash"
run_cmd $P0 "ros2 pkg executables courier_bringup" 2.5
run_cmd $P0 "clear" 0.3

phase 1 "Launch Gazebo (headless), Nav2, AMCL, RViz and the mission manager"
type_cmd $P0 "scripts/sim_up.sh mission rviz:=true trial_id:=demo_full log_dir:=data/raw/demo_full obstacles:=late:route_block"
phase 4 "Launch Gazebo (headless), Nav2, AMCL, RViz and the mission manager"
wait_log "goal 0: (" 600
phase 8 "Mission: 6 waypoints through NavigateToPose"
tm split-window -v -l 12 -t $P0 "bash --rcfile $STATE/bashrc -i"
P1=demo:0.1
sleep 1
tm send-keys -t $P1 "cd courier && source ros2_ws/install/setup.bash && clear" Enter
wait_idle $P1 60
wait_log "goal 1: (" 600
phase 1 "Second terminal: drop a box onto leg 2 of the route"
run_cmd $P1 "# drop a box onto leg 2 of the route while the robot drives" 0.3
run_cmd $P1 "python3 scripts/spawn_obstacles.py --set route_block" 1
phase 8 "Mission: the box is in the costmap; the planner routes around it"
wait_log "trial demo_full finished" 1200
phase 4 "Mission finished; the launch shuts down"
wait_idle $P0 120
phase 1 "Trial result, written by the mission manager"
run_cmd $P1 "clear" 0.3
run_cmd $P1 "cut -d, -f1,8,11,12,16,17 data/raw/demo_full/trials.csv | column -s, -t" 6

touch "$STATE/stop"
wait "$RECORDER"
RECORDER=
mkdir -p "$REPO_DIR/data/raw/demo_full"
cp "$WORK/courier/data/raw/demo_full/"* "$REPO_DIR/data/raw/demo_full/"
grep -a -o "trial demo_full finished[^\r]*" "$STATE/pane0.log" | head -1
