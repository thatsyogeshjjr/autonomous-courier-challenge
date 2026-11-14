#!/usr/bin/env bash
# Start the headless Gazebo world and a ROS 2 stack in one command.
#
# Usage (from anywhere): scripts/sim_up.sh [bridge|mapping|nav|mission] [extra launch args...]
#   bridge  - simulator + Gazebo<->ROS bridge only (M0-M2 tests)
#   mapping - simulator + bridge + SLAM Toolbox (M3 mapping)
#   nav     - simulator + bridge + map server, AMCL and Nav2 (M3)
#   mission - nav + the waypoint mission manager (M4)
# Ctrl-C stops everything this script started.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
STACK="${1:-nav}"; shift || true
WORLD="${WORLD:-$REPO_DIR/worlds/tugbot_warehouse_m1.sdf}"
LOG_DIR="${LOG_DIR:-${TMPDIR:-/tmp}}"

source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
cd "$REPO_DIR"

cleanup() {
  kill $(jobs -p) 2>/dev/null || true
  pkill -f "$(basename "$WORLD")" 2>/dev/null || true
  pkill -f "__node:=tugbot_bridge" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

gz sim -s -r --headless-rendering "$WORLD" > "$LOG_DIR/gz_sim.log" 2>&1 &
echo "gz sim started (log: $LOG_DIR/gz_sim.log)"

case "$STACK" in
  bridge)  ros2 launch courier_bringup bridge.launch.py "$@" ;;
  mapping) ros2 launch courier_bringup mapping.launch.py "$@" ;;
  nav)     ros2 launch courier_bringup nav.launch.py "$@" ;;
  mission) ros2 launch courier_bringup mission.launch.py "$@" ;;
  *) echo "unknown stack: $STACK" >&2; exit 2 ;;
esac
