#!/usr/bin/env bash
# Stop every simulator, bridge and Nav2 process started by this repository's scripts.
# Kept as a script so the match patterns never appear in the caller's command line
# (pkill -f would otherwise match the calling shell).
pkill -f "gz sim -s -r" 2>/dev/null || true
pkill -f "ros2 launch courier_bringup" 2>/dev/null || true
pkill -f "__node:=tugbot_bridge" 2>/dev/null || true
for exe in amcl map_server controller_server planner_server behavior_server bt_navigator \
           collision_monitor lifecycle_manager static_transform_publisher async_slam_toolbox_node \
           mission_manager cloud_to_scan rviz2 wheel_pid; do
  pkill -f "lib/[a-z0-9_]*/$exe" 2>/dev/null || true
done
sleep 3
