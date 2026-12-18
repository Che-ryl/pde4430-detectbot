#!/usr/bin/env python3
"""
waypoints.py: drive through a list of waypoints, one after another, with Nav2.

Uses BasicNavigator from Nav2 Simple Commander. Each waypoint is sent as its own
goal, and the script reports whether the robot reached it before sending the next.

Parameter:
  waypoints  flat list of floats: x1, y1, yaw1, x2, y2, yaw2, ...  (map frame,
             metres and radians). Use decimals, such as 0.0 and not 0.
Usage:
  ros2 run detectbot_description waypoints --ros-args -p use_sim_time:=true \
      -p waypoints:="[3.9, -1.1, 0.0, 2.0, 2.0, 1.57, 0.0, 0.0, 0.0]"
"""
import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.parameter import Parameter

from detectbot_description.nav_helpers import go_to


def main():
    rclpy.init()
    navigator = BasicNavigator()
    navigator.declare_parameter('waypoints', Parameter.Type.DOUBLE_ARRAY)
    flat = navigator.get_parameter('waypoints').value

    if not flat or len(flat) % 3 != 0:
        navigator.get_logger().error(
            'Give -p waypoints:="[x1, y1, yaw1, x2, y2, yaw2, ...]" as floats')
        rclpy.shutdown()
        return
    waypoints = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]

    navigator.waitUntilNav2Active()  # waits for amcl and bt_navigator
    reached = 0
    for number, (x, y, yaw) in enumerate(waypoints, start=1):
        navigator.get_logger().info(
            f'Waypoint {number}/{len(waypoints)}: x={x:.2f} y={y:.2f} yaw={yaw:.2f}')
        if go_to(navigator, x, y, yaw):
            reached += 1
            navigator.get_logger().info(f'Waypoint {number} reached')
        else:
            navigator.get_logger().warn(f'Waypoint {number} NOT reached, continuing')

    navigator.get_logger().info(f'Done: reached {reached} of {len(waypoints)} waypoints')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
