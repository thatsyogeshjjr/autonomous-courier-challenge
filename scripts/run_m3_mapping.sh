#!/usr/bin/env bash
# M3 mapping from a fresh simulator: seeded exploration, SLAM pose check, map save.
#
# Usage: scripts/run_m3_mapping.sh <label> <duration_s> <seed> [map_out_basename]
# The SLAM pose (map -> base_link) is compared with ground truth for 5 s at the end,
# so the map's internal consistency is measured, not only its coverage.
set -eo pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
LABEL="${1:?label}"; DURATION="${2:-600}"; SEED="${3:-1}"
OUT="${4:-$REPO_DIR/maps/candidates/$LABEL}"
LOG_DIR="${TMPDIR:-/tmp}"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
trap "$REPO_DIR/scripts/stop_sim.sh" EXIT
"$REPO_DIR/scripts/stop_sim.sh"
mkdir -p "$(dirname "$OUT")"
( cd "$REPO_DIR" && exec gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf > "$LOG_DIR/gz_map.log" 2>&1 & )
( exec ros2 launch courier_bringup mapping.launch.py > "$LOG_DIR/mapping_$LABEL.log" 2>&1 & )
timeout 90 bash -c 'until ros2 topic echo /map --once >/dev/null 2>&1; do sleep 1; done'
python3 "$REPO_DIR/scripts/explore_mapping.py" --duration "$DURATION" --seed "$SEED"
python3 "$REPO_DIR/scripts/localization_test.py" --mode stationary --duration 5 --tag "map_${LABEL}_endpose" --config "slam_$LABEL"
ros2 run nav2_map_server map_saver_cli -f "$OUT" --ros-args -p use_sim_time:=true
python3 "$REPO_DIR/scripts/map_coverage.py" "$OUT.yaml" --label "$LABEL"
