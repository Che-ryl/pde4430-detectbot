import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    desc = get_package_share_directory('detectbot_description')
    bay = get_package_share_directory('assessment_bay')

    robot_description = xacro.process_file(
        os.path.join(desc, 'urdf', 'detectbot.urdf.xacro')).toxml()

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bay, 'launch', 'assessment_bay.launch.py')))

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'detectbot',
                        '-x', '0.0', '-y', '-2.6', '-z', '0.08', '-Y', '1.5708'])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
              arguments=[
                  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                  '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                  '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                  '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                  '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                  '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                  '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
              ])

    return LaunchDescription([world, rsp, spawn, bridge])
