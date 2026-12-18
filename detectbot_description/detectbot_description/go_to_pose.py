#!/usr/bin/env python3
"""
go_to_pose.py: send one navigation goal to Nav2 from the command line.

Uses BasicNavigator from Nav2 Simple Commander. Nav2 must already be running
(sim.launch.py and nav.launch.py).

Parameters (map frame): x and y in metres, yaw in radians.
Usage:
  ros2 run detectbot_description go_to_pose --ros-args -p use_sim_time:=true \
      -p x:=3.0 -p y:=-1.0 -p yaw:=0.0
Pick x and y inside the arena: use RViz 'Publish Point' and read the coordinates
from `ros2 topic echo /clicked_point`.
"""
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator

from detectbot_description.nav_helpers import go_to


def main():
    rclpy.init()
    navigator = BasicNavigator()
    navigator.declare_parameter('x', 0.0)
    navigator.declare_parameter('y', 0.0)
    navigator.declare_parameter('yaw', 0.0)
    x = navigator.get_parameter('x').value
    y = navigator.get_parameter('y').value
    yaw = navigator.get_parameter('yaw').value

    navigator.waitUntilNav2Active()  # waits for amcl and bt_navigator
    reached = go_to(navigator, x, y, yaw)
    navigator.get_logger().info('Goal reached' if reached else 'Goal NOT reached')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
