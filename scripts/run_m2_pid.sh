#!/usr/bin/env bash
# Run the M2 wheel-speed step tests: P, PI and PID, several repetitions each.
#
# Every run starts a fresh headless simulator and bridge (see run_m1_kinematics.sh for
# why), starts the wheel_pid node with that run's gains, publishes one speed step, and
# logs the wheel-speed loop to data/raw/m2/<controller>_run<rep>.csv.
#
# Usage: scripts/run_m2_pid.sh [repetitions]
set -eo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REPS="${1:-3}"
WORLD="$REPO_DIR/worlds/tugbot_warehouse_m1.sdf"
RAW_DIR="$REPO_DIR/data/raw/m2"
LOG_DIR="${TMPDIR:-/tmp}"

# Fixed gains, not tuned: the Tugbot's wheel speeds track the DiffDrive command
# exactly (docs/02_m1_kinematics.md), so tuning would not change the result.
declare -A GAINS=(
  [P]="-p kp:=0.5 -p ki:=0.0 -p kd:=0.0"
  [PI]="-p kp:=0.5 -p ki:=1.0 -p kd:=0.0"
  [PID]="-p kp:=0.5 -p ki:=1.0 -p kd:=0.05"
)

source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"

stop_all() {
  pkill -f "$WORLD" 2>/dev/null || true
  pkill -f "courier_bringup bridge.launch.py" 2>/dev/null || true
  pkill -f "__node:=tugbot_bridge" 2>/dev/null || true
  pkill -f "lib/courier_bringup/wheel_pid" 2>/dev/null || true
  sleep 3
}

start_sim() {
  gz sim -s -r --headless-rendering "$WORLD" > "$LOG_DIR/gz_m2.log" 2>&1 &
  ros2 launch courier_bringup bridge.launch.py > "$LOG_DIR/bridge_m2.log" 2>&1 &
  timeout 60 bash -c 'until ros2 topic echo /odom --once >/dev/null 2>&1; do sleep 1; done'
  sleep 3
}

mkdir -p "$RAW_DIR"
rm -f "$RAW_DIR"/*.csv
trap stop_all EXIT

for controller in P PI PID; do
  for rep in $(seq 1 "$REPS"); do
    stop_all
    start_sim
    csv="$RAW_DIR/${controller}_run${rep}.csv"
    ros2 run courier_bringup wheel_pid --ros-args ${GAINS[$controller]} -p output_limit:=3.0 \
      -p log_path:="$csv" > "$LOG_DIR/wheel_pid_m2.log" 2>&1 &
    sleep 3
    python3 "$REPO_DIR/scripts/pid_step_test.py" --speed 0.3 --step-duration 6 --tail-duration 2
    sleep 1
    if [ ! -s "$csv" ]; then
      echo "ERROR: no log written for $controller run $rep (see $LOG_DIR/wheel_pid_m2.log)" >&2
      exit 1
    fi
    echo "done: $controller run $rep -> $csv"
    stop_all
  done
done
echo "All M2 runs finished."
