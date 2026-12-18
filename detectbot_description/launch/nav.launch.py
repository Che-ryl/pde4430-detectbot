"""
nav.launch.py: bring up Nav2 on the saved arena map (AMCL localisation, no SLAM).

Run this in a second terminal while sim.launch.py is running.

What it starts:
  1. nav2_bringup (map_server, amcl, planner, controller, behaviours, BT navigator,
     velocity smoother) using maps/arena.yaml and config/nav2_params.yaml.
  2. twist_stamper. Nav2 on Jazzy publishes geometry_msgs/Twist, but the Jazzy
     diff_drive_controller only accepts TwistStamped. Nav2's output topic is
     renamed to /cmd_vel_nav2 and the stamper republishes it on /cmd_vel.

Usage:
  ros2 launch detectbot_description nav.launch.py
Send goals with the '2D Goal Pose' tool in RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    desc_share = get_package_share_directory('detectbot_description')
    bringup_share = get_package_share_directory('nav2_bringup')

    # Everything Nav2 publishes on cmd_vel goes to /cmd_vel_nav2 instead
    nav2 = GroupAction([
        SetRemap(src='cmd_vel', dst='cmd_vel_nav2'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': os.path.join(desc_share, 'maps', 'arena.yaml'),
                'params_file': os.path.join(desc_share, 'config', 'nav2_params.yaml'),
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_composition': 'False',
            }.items()),
    ])

    # Twist -> TwistStamped for the diff_drive_controller
    stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        remappings=[('cmd_vel_in', '/cmd_vel_nav2'),
                    ('cmd_vel_out', '/cmd_vel')],
        parameters=[{'frame_id': 'base_link', 'use_sim_time': True}])

    return LaunchDescription([nav2, stamper])
