"""
nav_helpers.py: small helpers shared by go_to_pose.py and waypoints.py.

make_pose builds a PoseStamped in the map frame from x, y and yaw.
go_to sends one goal to Nav2 through BasicNavigator (Nav2 Simple Commander),
logs the remaining distance while the robot drives, and returns True if the
robot reached the goal.
"""
import math

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult


def make_pose(navigator, x, y, yaw):
    """PoseStamped in the map frame. x and y in metres, yaw in radians."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def go_to(navigator, x, y, yaw):
    """Drive to (x, y, yaw) in the map frame. Blocks until Nav2 finishes. True on success."""
    navigator.goToPose(make_pose(navigator, x, y, yaw))
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            navigator.get_logger().info(
                f'Distance remaining: {feedback.distance_remaining:.2f} m',
                throttle_duration_sec=2.0)
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        return True
    navigator.get_logger().warn(f'Goal ({x:.2f}, {y:.2f}) ended with {result}')
    return False
