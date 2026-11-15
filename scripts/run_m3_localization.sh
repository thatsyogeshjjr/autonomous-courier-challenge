#!/usr/bin/env bash
# M3 localization tests from a fresh simulator each run.
#
# Usage: scripts/run_m3_localization.sh <config_label> [params_file] [map_yaml]
# Runs one stationary test (60 s) and one goal test (3 goals), tagged with the label.
set -eo pipefail
REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
LABEL="${1:?config label}"
PARAMS="${2:-$REPO_DIR/ros2_ws/src/courier_bringup/config/nav2_params.yaml}"
MAP="${3:-$REPO_DIR/maps/courier_map.yaml}"
GOALS="${GOALS:-2,0;0,3;-2,-1}"
LOG_DIR="${TMPDIR:-/tmp}"
source /opt/ros/jazzy/setup.bash
source "$REPO_DIR/ros2_ws/install/setup.bash"
source "$REPO_DIR/scripts/stack_lib.sh"

trap "$REPO_DIR/scripts/stop_sim.sh" EXIT
start_nav "$PARAMS" "$MAP" "$LOG_DIR/nav_$LABEL.log"
python3 "$REPO_DIR/scripts/localization_test.py" --mode stationary --duration 60 --tag "${LABEL}_stationary" --config "$LABEL"
python3 "$REPO_DIR/scripts/localization_test.py" --mode goals --goals "$GOALS" --tag "${LABEL}_goals" --config "$LABEL"
