#!/usr/bin/env bash
# Check the mission_manager /clock watchdog: start the node with use_sim_time and no clock,
# let the watchdog recreate the clock subscription (30 s), then publish /clock and confirm the
# node's sim time advances (next watchdog line). Isolated ROS domain 77, no simulator needed.
# Usage: scripts/test_clock_watchdog.sh [log_dir]   (run from the repository root)
LOG="${1:-$(mktemp -d)}"; mkdir -p "$LOG"
export ROS_DOMAIN_ID=77
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
setsid ros2 run courier_bringup mission_manager --ros-args -p use_sim_time:=true -p log_dir:=$LOG -p trial_id:=clocktest -p waypoints_file:=$PWD/ros2_ws/src/courier_bringup/config/waypoints.yaml > $LOG/mm.log 2>&1 & MM=$!
sleep 40   # first watchdog at 30 s: no /clock yet -> resubscribe
setsid python3 - > /dev/null 2>&1 <<'PY' & PUB=$!
import rclpy, time
from rosgraph_msgs.msg import Clock
rclpy.init(); n = rclpy.create_node('fake_clock'); p = n.create_publisher(Clock, '/clock', 10)
t = 1.0
while True:
    m = Clock(); m.clock.sec = int(t); p.publish(m); t += 0.1; time.sleep(0.1)
PY
sleep 30   # second watchdog at 60 s: sim time must now be > 0
kill -INT -- -$MM -$PUB; sleep 2; kill -KILL -- -$MM -$PUB 2>/dev/null
grep -a 'waiting to start\|recreating' $LOG/mm.log
