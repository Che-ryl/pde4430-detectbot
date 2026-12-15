"""
sim.launch.py: start the assessment_bay world and spawn DetectBot with ros2_control.

What it starts:
  1. The assessment_bay world (from the assessment_bay package).
  2. robot_state_publisher, which publishes the Xacro-processed robot description.
  3. ros_gz_sim 'create', which spawns the robot on the start pad.
  4. ros_gz_bridge for /clock, /scan and the camera topics.
  5. The ros2_control spawners, one after another:
       joint_state_broadcaster, diff_drive_controller, claw_controller.
     The drive controller's cmd_vel and odom topics are remapped to /cmd_vel and /odom.
  6. A one-off command that holds the claws folded until you command them.
  7. RViz with the DetectBot configuration (optional).

Arguments:
  render_engine  ogre (default, works in a VM) or ogre2
  spawn_objects  true (default) or false for an empty arena
  layout         fixed (default) or random object positions
  seed           integer seed for the random layout (-1 means a new one each run)
  rviz           true (default) or false

Usage:
  ros2 launch detectbot_description sim.launch.py
  ros2 launch detectbot_description sim.launch.py layout:=random seed:=7
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('detectbot_description')
    bay_share = get_package_share_directory('assessment_bay')

    # Process the Xacro into a plain URDF string
    robot_description = xacro.process_file(
        os.path.join(desc_share, 'urdf', 'detectbot.urdf.xacro')).toxml()

    # 1. The arena. These arguments are passed straight through to the world.
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bay_share, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={
            'render_engine': LaunchConfiguration('render_engine'),
            'spawn_objects': LaunchConfiguration('spawn_objects'),
            'layout': LaunchConfiguration('layout'),
            'seed': LaunchConfiguration('seed'),
        }.items())

    # 2. Publishes TF for the robot links and the robot_description topic
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}])

    # 3. Spawn on the start pad, facing the bay (claws are folded in the model itself)
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'detectbot',
                   '-x', '0.0', '-y', '-2.6', '-z', '0.08', '-Y', '1.5708'])

    # 4. Sensor and clock bridge (Gazebo to ROS). /scan only carries data if
    #    use_lidar is true in detectbot.urdf.xacro.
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

    claw_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['claw_controller',
                   '--controller-manager-timeout', '60'])

    # 6. Hold the claws folded until the user commands them
    hold_claws_folded = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '/claw_controller/commands',
             'std_msgs/msg/Float64MultiArray', '{data: [0.0, 0.0]}'],
        output='screen')

    # Start the controllers one after another, after the robot has spawned
    start_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[joint_state_broadcaster]))
    start_diff = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_broadcaster,
                      on_exit=[diff_drive_controller]))
    start_claws = RegisterEventHandler(
        OnProcessExit(target_action=diff_drive_controller,
                      on_exit=[claw_controller]))
    fold_claws = RegisterEventHandler(
        OnProcessExit(target_action=claw_controller,
                      on_exit=[hold_claws_folded]))

    # 7. RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(desc_share, 'rviz', 'detectbot.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='Gazebo render engine: ogre or ogre2'),
        DeclareLaunchArgument('spawn_objects', default_value='true',
                              description='Spawn the spheres and cylinder'),
        DeclareLaunchArgument('layout', default_value='fixed',
                              description='Object layout: fixed or random'),
        DeclareLaunchArgument('seed', default_value='-1',
                              description='Seed for the random layout'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        world,
        robot_state_publisher,
        spawn,
        bridge,
        start_jsb,
        start_diff,
        start_claws,
        fold_claws,
        rviz,
    ])

