"""
sim.launch.py: start the assessment_bay world and spawn DetectBot with ros2_control.

What it starts:
  1. The assessment_bay world (from the assessment_bay package).
  2. robot_state_publisher, which publishes the Xacro-processed robot description.
  3. ros_gz_sim 'create', which spawns the robot on the start pad.
  4. ros_gz_bridge for /clock, /scan and the camera topics.
  5. The ros2_control spawners: joint_state_broadcaster, then diff_drive_controller.
     The controller's cmd_vel and odom topics are remapped to /cmd_vel and /odom.

Usage:
  ros2 launch detectbot_description sim.launch.py render_engine:=ogre   (VM)
  ros2 launch detectbot_description sim.launch.py                       (native)
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition


def generate_launch_description():
    desc_share = get_package_share_directory('detectbot_description')
    bay_share = get_package_share_directory('assessment_bay')

    render_engine = LaunchConfiguration('render_engine')

    # Process the Xacro into a plain URDF string
    robot_description = xacro.process_file(
        os.path.join(desc_share, 'urdf', 'detectbot.urdf.xacro')).toxml()

    # 1. The arena
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bay_share, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={'render_engine': render_engine}.items())

    # 2. Publishes TF for the robot links and the robot_description topic
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}])

    # 3. Spawn on the start pad, facing the bay
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'detectbot',
                   '-x', '0.0', '-y', '-2.6', '-z', '0.08', '-Y', '1.5708'])

    # 4. Sensor and clock bridge (Gazebo to ROS)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])

    # 5. Controllers. Each waits for the controller_manager (up to 60 s).
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager-timeout', '60'])

    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller',
                   '--controller-manager-timeout', '60',
                   '--controller-ros-args',
                   '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
                   '-r /diff_drive_controller/odom:=/odom'])

    # Start the controllers one after another, after the robot has spawned
    start_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[joint_state_broadcaster]))
    start_diff = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_broadcaster,
                      on_exit=[diff_drive_controller]))
                      
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(desc_share, 'rviz', 'detectbot.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre2',
                              description='Gazebo render engine: ogre (VM) or ogre2'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        world,
        robot_state_publisher,
        spawn,
        bridge,
        start_jsb,
        start_diff,
        rviz,
    ])
