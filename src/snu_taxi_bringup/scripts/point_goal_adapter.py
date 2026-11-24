#!/usr/bin/env python3
"""point_goal_adapter.py — RViz "Publish Point" click → point goal.

A clicked goal is a POINT: the lane direction there becomes the goal
heading. This node forwards each
geometry_msgs/PointStamped from the RViz Publish Point tool (/clicked_point)
as a snu_taxi_interfaces/GoalRequest with an ALL-ZERO quaternion — the
"no direction" sentinel route_planner resolves to the nearest lane by
distance — on the same goal_request topic route_planner and the planners
listen to. The "2D Goal Pose" arrow path (rviz_goal_adapter) is unchanged.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node

from snu_taxi_interfaces.msg import GoalRequest
from geometry_msgs.msg import PointStamped


class PointGoalAdapter(Node):
    def __init__(self) -> None:
        super().__init__("point_goal_adapter")
        ego = self.declare_parameter("ego_role_name", "ego_vehicle").value
        input_topic = self.declare_parameter("input_topic", "").value
        output_topic = self.declare_parameter("output_topic", "").value
        input_topic = input_topic or "/clicked_point"
        output_topic = output_topic or f"/route_planner/{ego}/goal_request"
        self._pub = self.create_publisher(GoalRequest, output_topic, 10)
        self._sub = self.create_subscription(
            PointStamped, input_topic, self._on_point, 10)
        self.get_logger().info(
            f"point_goal_adapter: {input_topic} (PointStamped) -> "
            f"{output_topic} (GoalRequest, no heading)")

    def _on_point(self, msg: PointStamped) -> None:
        req = GoalRequest()
        req.named_goal_id = ""
        req.pose.header = msg.header
        req.pose.pose.position = msg.point
        # All-zero quaternion = "no direction" (route_planner: nearest lane).
        req.pose.pose.orientation.x = 0.0
        req.pose.pose.orientation.y = 0.0
        req.pose.pose.orientation.z = 0.0
        req.pose.pose.orientation.w = 0.0
        self._pub.publish(req)
        self.get_logger().info(
            f"point goal forwarded: ({msg.point.x:.2f}, {msg.point.y:.2f}) "
            f"frame={msg.header.frame_id or '<empty>'}")


def main() -> None:
    rclpy.init()
    node = PointGoalAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
