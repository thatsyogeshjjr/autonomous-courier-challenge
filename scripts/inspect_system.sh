#!/usr/bin/env bash
# Capture the software versions and the live ROS 2 graph into a directory.
# Usage: scripts/inspect_system.sh [output_dir]
# Run while the simulation and bridge are up so the graph listings are complete.
set -eo pipefail  # ROS setup.bash reads unset variables, so -u is not usable here

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OUT_DIR="${1:-$REPO_DIR/docs/evidence/m0}"
mkdir -p "$OUT_DIR"

source /opt/ros/jazzy/setup.bash
if [ -f "$REPO_DIR/ros2_ws/install/setup.bash" ]; then
  source "$REPO_DIR/ros2_ws/install/setup.bash"
fi

{
  echo "# OS"; lsb_release -a 2>/dev/null || cat /etc/os-release
  echo; echo "# Kernel"; uname -a
  echo; echo "# ROS 2 distribution"; echo "${ROS_DISTRO:-unknown}"
  echo; echo "# ros2cli"; dpkg-query -W -f='${Version}\n' ros-jazzy-ros2cli 2>/dev/null || true
  echo; echo "# Gazebo"; gz sim --versions 2>/dev/null || true
  echo; echo "# Python"; python3 --version
  echo; echo "# Key ROS packages"
  for p in ros_gz_sim ros_gz_bridge nav2_bringup slam_toolbox ros2_control diff_drive_controller robot_localization tf2_tools; do
    echo -n "$p: "; dpkg-query -W -f='${Version}\n' "ros-jazzy-${p//_/-}" 2>/dev/null || echo "not installed"
  done
} > "$OUT_DIR/versions.txt"

{
  echo "# Nodes"; ros2 node list
  echo; echo "# Topics (with types)"; ros2 topic list -t
  echo; echo "# Services"; ros2 service list -t
  echo; echo "# Parameters of tugbot_bridge"; ros2 param list /tugbot_bridge 2>/dev/null || echo "(bridge node not running)"
} > "$OUT_DIR/graph.txt"

# Sample a few topics for rate and one message each, so the evidence is reproducible.
{
  for t in /clock /odom /tf /joint_state /scan/front /imu/data; do
    echo "## $t"
    rate="$(timeout 8 ros2 topic hz "$t" 2>&1 || true)"
    echo "$rate" | grep -m1 "average rate" || echo "no data within 8 s"
  done
} > "$OUT_DIR/topic_rates.txt"

echo "Wrote $OUT_DIR/versions.txt, graph.txt, topic_rates.txt"
