"""Robot interfaces shared by every stack: Gazebo bridge, lidar transforms, omni scan.

- ros_gz_bridge with config/bridge.yaml (cmd_vel, odom, tf, clock, sensors, ground truth)
- static transforms base_link -> front lidar and base_link -> omni lidar, from the
  Tugbot model SDF (scan_front_joint 0.221 0 0.1404; scan_omni_joint -0.1855 0 0.5318)
- cloud_to_scan: the omni lidar point cloud flattened to /scan/omni_2d (360 degrees, 20 m)

The Tugbot is part of the world file, so there is no robot_state_publisher; Gazebo's
DiffDrive publishes odom -> base_link and these static transforms add the sensor frames.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def static_tf(name, xyz, child):
    x, y, z = xyz
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=name,
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', child],
        parameters=[{'use_sim_time': True}],
    )


def generate_launch_description():
    share = get_package_share_directory('courier_bringup')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'bridge.launch.py'))),
        static_tf('base_to_front_lidar', (0.221, 0.0, 0.1404), 'tugbot/scan_front/scan_front'),
        static_tf('base_to_omni_lidar', (-0.1855, 0.0, 0.5318), 'tugbot/scan_omni/scan_omni'),
        Node(package='courier_bringup', executable='cloud_to_scan', name='cloud_to_scan',
             parameters=[{'use_sim_time': True}]),
    ])
