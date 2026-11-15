# Shared helpers for experiment runners; source after the ROS setup files.
# start_nav <params_file> <map_yaml> <log_file>: fresh simulator + Nav2, returns when Nav2 is active.

start_nav() {
  local params="$1" map="$2" log="$3"
  "$REPO_DIR/scripts/stop_sim.sh"
  ( cd "$REPO_DIR" && gz sim -s -r --headless-rendering "${WORLD:-$REPO_DIR/worlds/tugbot_warehouse_m1.sdf}" \
      > "${log%.log}_gz.log" 2>&1 & )
  ( cd "$REPO_DIR" && ros2 launch courier_bringup nav.launch.py params_file:="$params" map:="$map" \
      ${NAV_ARGS:-} > "$log" 2>&1 & )
  # Both lifecycle managers (localization and navigation) report active.
  local t=0
  until [ "$(grep -c 'Managed nodes are active' "$log" 2>/dev/null)" -ge 2 ]; do
    sleep 1; t=$((t + 1))
    if [ "$t" -ge 120 ]; then echo "Nav2 did not become active; see $log" >&2; return 1; fi
  done
  sleep 3
}
