"""
M3 localization and navigation on a saved map.

Brings up the robot interfaces (sensors.launch.py), Nav2's map server and AMCL
localization on maps/courier_map.yaml, and the Nav2 navigation stack configured by
nav2_params.yaml. Run the simulator first (worlds/tugbot_warehouse_m1.sdf), from the repository
root.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory('courier_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'sensors.launch.py'))
    )

    # map_server reads its map from yaml_filename in the parameters; write the map path there.
    loc_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={'use_sim_time': 'true', 'yaml_filename': map_yaml},
        convert_types=True,
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': loc_params,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    # Navigation nodes are launched directly, not through nav2_bringup's navigation_launch.py,
    # which also starts docking_server and waypoint_follower. The Tugbot has no charging dock,
    # and docking_server aborts bringup without dock plugins. Velocity commands from the
    # controller and behaviors pass through the collision monitor (cmd_vel_smoothed -> cmd_vel).
    bt_xml = os.path.join(
        get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
        'navigate_to_pose_w_replanning_and_recovery.xml')
    nav_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={'use_sim_time': 'true', 'default_nav_to_pose_bt_xml': bt_xml},
        convert_types=True,
    )
    cmd_remap = [('cmd_vel', 'cmd_vel_smoothed')]
    navigation_nodes = [
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[nav_params], remappings=cmd_remap),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[nav_params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[nav_params], remappings=cmd_remap),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[nav_params]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor',
             output='screen', parameters=[nav_params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': [
                 'controller_server', 'planner_server', 'behavior_server',
                 'bt_navigator', 'collision_monitor']}]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.abspath('maps/courier_map.yaml'),
                              description='Saved map; default assumes launch from the '
                                          'repository root'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'nav2_params.yaml')),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz with config/nav.rviz (map, pose, scans, '
                                          'plans, costmaps)'),
        sensors,
        localization,
        *navigation_nodes,
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'nav.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
