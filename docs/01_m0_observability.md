# 01 — M0: Workspace and ROS 2 observability

## Reproducible launch

Build the workspace, then run the simulator and the bridge in two terminals.

```bash
# Terminal 1 — Gazebo server (see docs/00_environment.md for the world path)
gz sim -s -r --headless-rendering \
  "$HOME/.gz/fuel/fuel.gazebosim.org/openrobotics/worlds/tugbot in warehouse/2/tugbot_warehouse.sdf"

# Terminal 2 — build and bridge Gazebo topics into ROS 2
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch courier_bringup bridge.launch.py
```

`scripts/inspect_system.sh` captures the versions, the node, topic, service
and parameter listings, and sampled topic rates into `docs/evidence/m0/`.

## Node and topic inspection

Captured in `docs/evidence/m0/graph.txt` and `topic_rates.txt`.

Only one node is running: `/tugbot_bridge`, the `ros_gz_bridge`
`parameter_bridge`. The robot itself is inside Gazebo and is not a ROS
node.

Sampled rates (average, measured with `ros2 topic hz`):

| Topic | Type | Rate (Hz) | Frame |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | ~94–159 | — |
| `/odom` | `nav_msgs/Odometry` | ~18 | `odom` → `base_link` |
| `/tf` | `tf2_msgs/TFMessage` | ~18 | `odom` → `base_link` |
| `/joint_state` | `sensor_msgs/JointState` | ~90–297 | joints `wheel_left_joint`, `wheel_right_joint`, … |
| `/scan/front` | `sensor_msgs/LaserScan` | ~8–29 | `tugbot/scan_front/scan_front` |
| `/imu/data` | `sensor_msgs/Imu` | ~27–93 | `tugbot/imu_link/imu` |

The rates vary between captures because the simulator runs as fast as the
host allows, not in real time. Rates are a property of the host, not of the
robot, and should not be compared across machines without re-measuring.

Five or more relevant interfaces, and what each one means:

1. `/cmd_vel` (`geometry_msgs/Twist`) — the velocity command into the
   robot. The bridge forwards it to the Gazebo topic
   `/model/tugbot/cmd_vel`.
2. `/odom` (`nav_msgs/Odometry`) — the wheel-odometry estimate of the base
   pose in the `odom` frame, produced by the Gazebo drive plugin.
3. `/tf` — the transform tree. Here it carries only `odom → base_link`.
4. `/joint_state` (`sensor_msgs/JointState`) — wheel and joint positions and
   velocities. `wheel_left_joint` and `wheel_right_joint` are the
   measurement the wheel-speed controller will use in M2.
5. `/scan/front` (`sensor_msgs/LaserScan`) — range measurements from the
   front lidar in the frame `tugbot/scan_front/scan_front`.
6. `/clock` (`rosgraph_msgs/Clock`) — simulation time, bridged from Gazebo.
   Nodes should set `use_sim_time:=true` so their timestamps match the
   simulation.

## Transform tree

The `/tf` message and the `/odom` message captured in M0 both contain the
edge `odom → base_link` and nothing else. Sensor frames such as
`tugbot/scan_front/scan_front` and `tugbot/imu_link/imu` appear only as the
`frame_id` of their sensor messages in that capture. Whether any other
transforms are published on `/tf` at other times has not been checked. The
`map` frame does not exist yet; it is added in M3 with SLAM and localization.

## Bridge configuration fixes (this milestone)

- Removed a duplicate `/scan` entry that bridged the same Gazebo topic as
  `/scan/front`. Nothing in the repository used `/scan`.
- Removed a second copy of the back-camera `depth/camera_info` and
  `depth/points` bridges. The bridge reported the same ROS topic twice.
- A launch now reports one `tugbot_bridge` node. Running the launch file
  twice in the same session creates a second node with the same name, which
  `ros2 node list` warns about.

## Acceptance evidence

| Criterion | Evidence |
|---|---|
| Reproducible launch | Commands above; `bridge.launch.py` brings up the bridge with no manual edits. |
| ROS 2 inspection | `docs/evidence/m0/graph.txt`; the explanations above for 6 interfaces. |
| Version record | `docs/00_environment.md`, `docs/evidence/m0/versions.txt`. |
| Repository | Build, install and log output is untracked (`.gitignore`, commit `ef23449`). |
