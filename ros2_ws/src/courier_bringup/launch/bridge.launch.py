"""
Gazebo <-> ROS 2 bridge for the Tugbot (config/bridge.yaml).

With odom_noise set to a level other than 'none' (M5 test D), the bridge publishes the
simulator's odometry and odom -> base_link transform on /odom_raw/odom and /odom_raw/tf, and
courier_bringup/odom_noise.py (started by sensors.launch.py) republishes a noisy version on
/odom and /tf.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    config_file = LaunchConfiguration('config_file')
    noisy = PythonExpression(["'", LaunchConfiguration('odom_noise'), "' != 'none'"])

    def bridge(condition, remappings):
        return Node(package='ros_gz_bridge', executable='parameter_bridge', name='tugbot_bridge',
                    output='screen', parameters=[{'config_file': config_file}],
                    remappings=remappings, condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(get_package_share_directory('courier_bringup'),
                                       'bridge.yaml'),
            description='Path to the Gazebo-ROS bridge YAML configuration'),
        DeclareLaunchArgument('odom_noise', default_value='none',
                              description='none | low | medium | high (see odom_noise.py)'),
        bridge(UnlessCondition(noisy), []),
        bridge(IfCondition(noisy), [('/odom', '/odom_raw/odom'), ('/tf', '/odom_raw/tf')]),
    ])
