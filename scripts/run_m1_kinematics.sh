#!/usr/bin/env bash
# Run the M1 kinematic check: every profile, several repetitions, each from a fresh simulator.
#
# Each run restarts Gazebo and the bridge so the robot starts from the pose in
# worlds/tugbot_warehouse_m1.sdf. Teleporting the robot mid-session was tried and
# left the drive unresponsive, so it is not used.
#
# Usage: scripts/run_m1_kinematics.sh [repetitions]
set -eo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REPS="${1:-3}"
WORLD="$REPO_DIR/worlds/tugbot_warehouse_m1.sdf"
SUMMARY="$REPO_DIR/results/reports/m1_kinematics_summary.csv"
LOG_DIR="${TMPDIR:-/tmp}"

source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"

stop_sim() {
  pkill -f "tugbot_warehouse_m1.sdf" 2>/dev/null || true
  pkill -f "courier_bringup bridge.launch.py" 2>/dev/null || true
  # Bridge nodes outlive their launch file when it is killed; match the node name itself.
  pkill -f "__node:=tugbot_bridge" 2>/dev/null || true
  sleep 3
}

start_sim() {
  gz sim -s -r --headless-rendering "$WORLD" > "$LOG_DIR/gz_m1.log" 2>&1 &
  ros2 launch courier_bringup bridge.launch.py > "$LOG_DIR/bridge_m1.log" 2>&1 &
  # Wait for the bridge to deliver odometry before starting a run.
  timeout 60 bash -c 'until ros2 topic echo /odom --once >/dev/null 2>&1; do sleep 1; done'
  # Let the robot settle on the ground plane before the command starts.
  sleep 3
}

rm -f "$SUMMARY" "$REPO_DIR"/data/raw/m1/*.csv
trap stop_sim EXIT

for profile in straight rotate square; do
  for rep in $(seq 1 "$REPS"); do
    stop_sim
    start_sim
    python3 "$REPO_DIR/scripts/kinematic_check.py" --profile "$profile" --repetition "$rep"
  done
done

echo "Summary: $SUMMARY"
