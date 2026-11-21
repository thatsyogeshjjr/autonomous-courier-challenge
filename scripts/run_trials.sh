#!/usr/bin/env bash
# Run N mission trials, each from a fresh simulator, and append each to <log_dir>/trials.csv.
#
# Usage: scripts/run_trials.sh <config_id> <n_trials> [extra mission.launch.py args...]
#   e.g. scripts/run_trials.sh baseline 10
#        scripts/run_trials.sh speed_0.5 10 params_file:=/abs/path/nav2_speed05.yaml speed_limit_mps:=0.5
# Environment:
#   LOG_DIR_DATA   output directory (default data/raw/m4)
#   OBSTACLES      obstacle set from config/obstacles.yaml spawned before each trial (default: none)
#   LATE_OBSTACLES obstacle set spawned during the mission, when OBSTACLE_TRIGGER (a regex) first
#                  appears in the mission log, e.g. 'goal 1: \(8' = right after goal 2 is sent
#   WALL_TIMEOUT   wall-clock limit per trial in seconds (default 1500)
set -o pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONFIG="${1:?config id}"; N="${2:-10}"; shift 2 || true
DATA_DIR="${LOG_DIR_DATA:-data/raw/m4}"
WALL_TIMEOUT="${WALL_TIMEOUT:-1500}"
LOG_DIR="${TMPDIR:-/tmp}"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
cd "$REPO_DIR"
trap "$REPO_DIR/scripts/stop_sim.sh" EXIT

for i in $(seq 1 "$N"); do
  id="${CONFIG}_t$(printf %02d "$i")"
  echo "=== trial $id"
  "$REPO_DIR/scripts/stop_sim.sh"
  ( exec gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf > "$LOG_DIR/gz_$id.log" 2>&1 & )
  if [ -n "${OBSTACLES:-}" ] && [ "${OBSTACLES}" != "none" ]; then
    python3 scripts/spawn_obstacles.py --set "$OBSTACLES" || echo "obstacle spawn failed for $id"
  fi
  rm -f "$LOG_DIR/mission_$id.log"
  OBS_LABEL="${OBSTACLES:-none}"
  spawner=""
  if [ -n "${LATE_OBSTACLES:-}" ]; then
    OBS_LABEL="late:$LATE_OBSTACLES"
    ( until grep -aEq "${OBSTACLE_TRIGGER:?}" "$LOG_DIR/mission_$id.log" 2>/dev/null; do sleep 0.5; done
      python3 scripts/spawn_obstacles.py --set "$LATE_OBSTACLES" ) &
    spawner=$!
  fi
  timeout "$WALL_TIMEOUT" ros2 launch courier_bringup mission.launch.py \
      trial_id:="$id" config_id:="$CONFIG" log_dir:="$DATA_DIR" obstacles:="$OBS_LABEL" "$@" \
      > "$LOG_DIR/mission_$id.log" 2>&1
  status=$?
  [ "$status" -ne 0 ] && echo "launch for $id exited with $status (see $LOG_DIR/mission_$id.log)"
  if ! grep -q "^$id," "$DATA_DIR/trials.csv" 2>/dev/null; then
    # The mission manager never wrote a row (crash or wall-clock timeout); record the failure
    # rather than dropping the trial.
    python3 - "$DATA_DIR/trials.csv" "$id" "$CONFIG" "$status" <<'PY'
import csv, os, sys
from courier_bringup.mission_manager import TRIAL_FIELDS
path, tid, cfg, status = sys.argv[1:]
new = not os.path.exists(path)
with open(path, 'a', newline='') as f:
    w = csv.DictWriter(f, fieldnames=TRIAL_FIELDS, restval='')
    if new:
        w.writeheader()
    w.writerow({'trial_id': tid, 'config_id': cfg, 'success': 0, 'goals_reached': 0,
                'termination': f'no result (launch exit {status})'})
PY
  fi
  [ -n "$spawner" ] && kill "$spawner" 2>/dev/null  # trigger never seen: stop waiting
  grep "^$id," "$DATA_DIR/trials.csv" | cut -d, -f1,8,9,11,12
done
