"""
M3 mapping: robot interfaces (sensors.launch.py) and SLAM Toolbox.

Starts SLAM Toolbox in online asynchronous mapping mode on the flattened omni scan
(/scan/omni_2d, see config/slam_toolbox.yaml). Run the simulator first, or use
scripts/sim_up.sh mapping.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory('courier_bringup')
    slam_share = get_package_share_directory('slam_toolbox')

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'sensors.launch.py'))
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(share, 'slam_toolbox.yaml'),
            'use_sim_time': 'true',
        }.items(),
    )

    return LaunchDescription([sensors, slam])
