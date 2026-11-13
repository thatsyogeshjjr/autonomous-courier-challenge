"""M3 mapping: Tugbot bridge, lidar static transform, and SLAM Toolbox.

Brings up the Gazebo bridge, publishes the static transform from base_link to the
front lidar frame (from the Tugbot SDF: scan_front_joint pose 0.221 0 0.1404), and
starts SLAM Toolbox in online asynchronous mapping mode. Run the simulator first:
  gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('courier_bringup')
    slam_share = get_package_share_directory('slam_toolbox')

    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'bridge.launch.py'))
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_front_lidar',
        arguments=[
            '--x', '0.221', '--y', '0.0', '--z', '0.1404',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link', '--child-frame-id', 'tugbot/scan_front/scan_front',
        ],
        parameters=[{'use_sim_time': True}],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(share, 'slam_toolbox.yaml'),
            'use_sim_time': 'true',
        }.items(),
    )

    return LaunchDescription([bridge, lidar_tf, slam])
