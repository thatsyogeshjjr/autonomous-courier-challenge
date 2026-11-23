"""
M4 autonomous waypoint mission: navigation stack (nav.launch.py) plus the mission manager.

Run from the repository root (or use scripts/sim_up.sh mission) with the simulator running.
Every argument of nav.launch.py is forwarded (map, params_file, rviz).

Mission arguments
  waypoints   YAML with a 'waypoints' list of {x, y, yaw} in the map frame
  trial_id    identifier written to every log row
  config_id   configuration label (for M5 experiment matrices)
  log_dir     where trials.csv and per-trial event/trace CSVs go
  The remaining arguments are recorded as trial metadata only. Use non-numeric trial and
  config identifiers (e.g. b01): launch converts numeric strings to numbers, which would not
  match the string parameters.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MISSION_ARGS = {
    'waypoints': ('', 'waypoint file (default: the installed config/waypoints.yaml)'),
    'trial_id': ('manual', 'trial identifier'),
    'config_id': ('baseline', 'configuration label'),
    'log_dir': ('data/raw/manual', 'output directory relative to the repository root '
                '(the experiment runners pass data/raw/m4_gate or data/raw/m5)'),
    'goal_timeout_s': ('120.0', 'simulated seconds per goal attempt'),
    'mission_timeout_s': ('900.0', 'simulated seconds for the whole mission'),
    'controller_gains': ('n/a', 'metadata'),
    'planner': ('NavFn', 'metadata'),
    'speed_limit_mps': ('0.3', 'metadata'),
    'noise': ('none', 'metadata'),
    'obstacles': ('none', 'metadata'),
    'shutdown_on_finish': ('true', 'stop the whole launch when the mission finishes'),
}


def generate_launch_description():
    share = get_package_share_directory('courier_bringup')
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'nav.launch.py')))
    lc = LaunchConfiguration
    mission = Node(
        package='courier_bringup', executable='mission_manager', name='mission_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'waypoints_file': lc('waypoints'),
            'trial_id': lc('trial_id'),
            'config_id': lc('config_id'),
            'log_dir': lc('log_dir'),
            'goal_timeout_s': lc('goal_timeout_s'),
            'mission_timeout_s': lc('mission_timeout_s'),
            'controller_gains': lc('controller_gains'),
            'planner': lc('planner'),
            'speed_limit_mps': lc('speed_limit_mps'),
            'noise': lc('noise'),
            'obstacles': lc('obstacles'),
        }],
    )
    shutdown = RegisterEventHandler(OnProcessExit(
        target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='mission finished'))]),
        condition=IfCondition(lc('shutdown_on_finish')))
    defaults = {k: v for k, (v, _) in MISSION_ARGS.items()}
    defaults['waypoints'] = os.path.join(share, 'waypoints.yaml')
    args = [DeclareLaunchArgument(k, default_value=defaults[k], description=d)
            for k, (_, d) in MISSION_ARGS.items()]
    return LaunchDescription([*args, nav, mission, shutdown])
