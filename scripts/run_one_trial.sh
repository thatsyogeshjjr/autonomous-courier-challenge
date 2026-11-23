#!/usr/bin/env bash
# Run one mission trial in an isolated simulator, so several can run in parallel.
#
# Usage: scripts/run_one_trial.sh <worker> <trial_id> <config_id> <data_dir> [mission.launch.py args...]
# Isolation: GZ_PARTITION separates Gazebo transport, ROS_DOMAIN_ID separates ROS 2 discovery.
# Every process of the trial runs in its own session and is killed by process group at the end;
# nothing outside the trial is touched (unlike stop_sim.sh, which stops everything).
# Environment: OBSTACLES (pre-spawned set), LATE_OBSTACLES + OBSTACLE_TRIGGER (set spawned when
# the regex first appears in the mission log), WALL_TIMEOUT (s, default 1500), LOG_DIR.
set -o pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
W="${1:?worker}"; ID="${2:?trial id}"; CONFIG="${3:?config id}"; DATA_DIR="${4:?data dir}"; shift 4
LOG_DIR="${LOG_DIR:-${TMPDIR:-/tmp}}"
mkdir -p "$LOG_DIR"
export GZ_PARTITION="courier_w$W"
export ROS_DOMAIN_ID=$((20 + W))
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
cd "$REPO_DIR"

setsid gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf > "$LOG_DIR/gz_$ID.log" 2>&1 &
GZ_PID=$!
cleanup() {
  for pg in $GZ_PID ${LAUNCH_PID:-}; do kill -INT -- -"$pg" 2>/dev/null; done
  sleep 3
  for pg in $GZ_PID ${LAUNCH_PID:-}; do kill -KILL -- -"$pg" 2>/dev/null; done
}
trap cleanup EXIT

if [ -n "${OBSTACLES:-}" ] && [ "$OBSTACLES" != "none" ]; then
  python3 scripts/spawn_obstacles.py --set "$OBSTACLES" > "$LOG_DIR/spawn_$ID.log" 2>&1 \
    || echo "obstacle spawn failed for $ID (see $LOG_DIR/spawn_$ID.log)"
fi
OBS_LABEL="${OBSTACLES:-none}"
rm -f "$LOG_DIR/mission_$ID.log"
if [ -n "${LATE_OBSTACLES:-}" ]; then
  OBS_LABEL="late:$LATE_OBSTACLES"
  ( until grep -aEq "${OBSTACLE_TRIGGER:?}" "$LOG_DIR/mission_$ID.log" 2>/dev/null; do sleep 0.5; done
    python3 scripts/spawn_obstacles.py --set "$LATE_OBSTACLES" > "$LOG_DIR/spawn_$ID.log" 2>&1 ) &
  SPAWNER=$!
fi
setsid timeout "${WALL_TIMEOUT:-1500}" ros2 launch courier_bringup mission.launch.py \
    trial_id:="$ID" config_id:="$CONFIG" log_dir:="$DATA_DIR" obstacles:="$OBS_LABEL" "$@" \
    > "$LOG_DIR/mission_$ID.log" 2>&1 &
LAUNCH_PID=$!
wait "$LAUNCH_PID"
status=$?
[ -n "${SPAWNER:-}" ] && kill "$SPAWNER" 2>/dev/null
if ! grep -q "^$ID," "$DATA_DIR/trials.csv" 2>/dev/null; then
  # No row from the mission manager (crash or wall-clock timeout): record the failure.
  python3 - "$DATA_DIR/trials.csv" "$ID" "$CONFIG" "$status" <<'PY'
import csv, fcntl, os, sys
from courier_bringup.mission_manager import TRIAL_FIELDS
path, tid, cfg, status = sys.argv[1:]
with open(path, 'a', newline='') as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    w = csv.DictWriter(f, fieldnames=TRIAL_FIELDS, restval='')
    if f.tell() == 0:
        w.writeheader()
    w.writerow({'trial_id': tid, 'config_id': cfg, 'success': 0, 'goals_reached': 0,
                'termination': f'no result (launch exit {status})'})
PY
fi
grep "^$ID," "$DATA_DIR/trials.csv" | cut -d, -f1,8,9,11,12
