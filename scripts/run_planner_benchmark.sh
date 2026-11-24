#!/usr/bin/env bash
# M5 test C: run planner_benchmark.py for every planner variant, each in a fresh isolated simulator.
# Usage: scripts/run_planner_benchmark.sh [reps=10]
set -o pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REPS="${1:-10}"
LOG_DIR="${LOG_DIR:-${TMPDIR:-/tmp}}"
export GZ_PARTITION=courier_planner ROS_DOMAIN_ID=29
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
cd "$REPO_DIR"
CFG=ros2_ws/src/courier_bringup/config
declare -A PARAMS=(
  [navfn]=$CFG/nav2_params.yaml
  [navfn_astar]=$CFG/m5_variants/planner_navfn_astar.yaml
  [smac2d]=$CFG/m5_variants/planner_smac2d.yaml
  [thetastar]=$CFG/m5_variants/planner_thetastar.yaml
)
for label in navfn navfn_astar smac2d thetastar; do
  setsid gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf > "$LOG_DIR/gz_planner_$label.log" 2>&1 &
  gz=$!
  setsid ros2 launch courier_bringup nav.launch.py params_file:="$PWD/${PARAMS[$label]}" \
      > "$LOG_DIR/nav_planner_$label.log" 2>&1 &
  nav=$!
  until [ "$(grep -c 'Managed nodes are active' "$LOG_DIR/nav_planner_$label.log")" -ge 2 ]; do sleep 1; done
  sleep 5
  python3 scripts/planner_benchmark.py --label "$label" --reps "$REPS"
  kill -INT -- -$nav -$gz 2>/dev/null; sleep 4; kill -KILL -- -$nav -$gz 2>/dev/null
done
