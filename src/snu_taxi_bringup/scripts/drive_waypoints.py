#!/usr/bin/env python3
"""drive_waypoints.py — drive an ordered waypoint list with the SNU Taxi stack.

Publishes one GoalRequest at a time on the route_planner goal topic and
advances to the next waypoint BEFORE the local planner starts slowing down for
the current goal, so the ego passes through instead of stopping at every
waypoint.

A waypoint is NOT a point to pass through. route_planner snaps it to the
nearest lane whose tangent agrees with the waypoint yaw, then runs Dijkstra
(shortest centerline distance, flat penalty per lane change) from the ego's
current lane to that lane. So the waypoints only have to say WHICH WAY ROUND
the map to go — corners, lane choice and obstacle avoidance are route_planner's
and the local planner's job.

Two consequences worth knowing before editing a route file:

* Put waypoints MID-LANE, never at a junction. Two lanes can leave the same
  point with nearly the same heading (at a junction, one turns off and one
  carries straight on); the snap picks by distance and will take
  the wrong one, forcing a long detour that no later waypoint can undo.
* Fewer is fine. Extra mid-lane waypoints on the same leg are idempotent —
  they re-state a route Dijkstra already picks — but they do keep the intended
  side after an avoidance manoeuvre pushes the ego off the committed chain.

The yaw is load-bearing: an all-zero quaternion is route_planner's "no
direction given" sentinel, which falls back to plain nearest lane and can pick
the opposite-direction sibling.

The last waypoint is the final goal: goal updates stop there so the planner
can stop at it.

  ~/lap_complete (Int32, out)    1, latched, once the ego has come to rest at
                                 the final goal (a recorder can close its bag
                                 on it and keep the final approach).
"""

from __future__ import annotations

import math
import os

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles, QoSProfile
from rclpy.qos import DurabilityPolicy, HistoryPolicy

from snu_taxi_interfaces.msg import GoalRequest
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32


class Waypoint:
    __slots__ = ("name", "x", "y", "yaw")

    def __init__(self, name: str, x: float, y: float, yaw: float) -> None:
        self.name, self.x, self.y, self.yaw = name, x, y, yaw


def load_route(path: str) -> tuple[list[Waypoint], str]:
    with open(path) as handle:
        data = yaml.safe_load(handle)
    entries = data.get("waypoints") or []
    if not entries:
        raise RuntimeError(f"{path} has no waypoints")
    waypoints = []
    for i, entry in enumerate(entries):
        if "yaw_deg" not in entry:
            # Not a defaultable field: without it the goal would fall back to
            # plain nearest lane and could commit the opposite direction.
            raise RuntimeError(
                f"{path} waypoint {i} has no yaw_deg (required — it pins the "
                "lane direction)")
        waypoints.append(Waypoint(
            str(entry.get("name", f"wp{i}")),
            float(entry["x"]), float(entry["y"]),
            math.radians(float(entry["yaw_deg"]))))
    return waypoints, str(data.get("map_id", "<unset>"))


class WaypointDriver(Node):
    def __init__(self) -> None:
        super().__init__("drive_waypoints")

        ego = self.declare_parameter(
            "ego_role_name", "ego_vehicle").value
        route_file = self.declare_parameter("route_file", "").value
        odom_topic = self.declare_parameter("ego_odometry_topic", "").value
        goal_topic = self.declare_parameter("goal_request_topic", "").value
        # Must stay above the distance at which the local planner starts
        # braking for a goal, or the ego stops at every waypoint instead of
        # driving through. Compared as straight-line distance, while the
        # planner measures remaining arc length — arc >= straight line, so
        # this margin only ever errs safe.
        self._advance_radius = float(
            self.declare_parameter("advance_radius_m", 30.0).value)
        republish_period = float(
            self.declare_parameter("republish_period_s", 0.5).value)

        if not route_file:
            raise RuntimeError("route_file must be set")
        if not os.path.isfile(route_file):
            raise RuntimeError(f"route_file does not exist: {route_file}")
        if not odom_topic:
            raise RuntimeError("ego_odometry_topic must be set")
        if not goal_topic:
            goal_topic = f"/route_planner/{ego}/goal_request"

        self._waypoints, map_id = load_route(route_file)
        self._index = 0
        self._completed = False
        self._ego_xy: tuple[float, float] | None = None
        self._handed_over = False
        # final-stop watch after the hand-over (see _watch_final_stop)
        self._rest_xy: tuple[float, float] | None = None
        self._rest_since = None

        self._goal_pub = self.create_publisher(GoalRequest, goal_topic, 10)
        # SensorDataQoS matches the GT localization publisher; a reliable
        # subscription would not connect.
        self._odom_sub = self.create_subscription(
            Odometry, odom_topic, self._on_odom,
            QoSPresetProfiles.SENSOR_DATA.value)
        # Latched: a recorder that subscribes after the lap ended still sees
        # the count, so a slow watcher cannot miss the one message that tells
        # it to close the bag.
        self._lap_pub = self.create_publisher(
            Int32, "~/lap_complete",
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._timer = self.create_timer(republish_period, self._tick)

        self.get_logger().info(
            f"drive_waypoints: {len(self._waypoints)} waypoints "
            f"(map_id={map_id}) from {route_file}")
        self.get_logger().info(
            f"  odom={odom_topic} -> goal={goal_topic}, "
            f"advance_radius={self._advance_radius:.1f} m")

    def _on_odom(self, msg: Odometry) -> None:
        self._ego_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _publish(self, waypoint: Waypoint) -> None:
        req = GoalRequest()
        req.named_goal_id = ""
        req.pose.header.stamp = self.get_clock().now().to_msg()
        req.pose.header.frame_id = "map"
        req.pose.pose.position.x = waypoint.x
        req.pose.pose.position.y = waypoint.y
        req.pose.pose.orientation.z = math.sin(waypoint.yaw * 0.5)
        req.pose.pose.orientation.w = math.cos(waypoint.yaw * 0.5)
        self._goal_pub.publish(req)

    def _tick(self) -> None:
        if self._ego_xy is None:
            self.get_logger().info(
                "waiting for ego odometry...", throttle_duration_sec=5.0)
            return
        if self._handed_over:
            self._watch_final_stop()
            return

        waypoint = self._waypoints[self._index]
        distance = math.hypot(waypoint.x - self._ego_xy[0],
                              waypoint.y - self._ego_xy[1])
        if distance > self._advance_radius:
            # Keep re-stating the goal until the ego is committed to it: a
            # single publish is lost whenever a subscriber is still matching.
            # Harmless while driving (route_planner ignores an unchanged goal),
            # and it stops well before the final approach, so the final stop
            # is never re-armed from under the planner.
            self._publish(waypoint)
            return

        if self._index == len(self._waypoints) - 1:
            self._handed_over = True
            self.get_logger().info(
                f"reached the final waypoint '{waypoint.name}' — stopping "
                "goal updates so the planner can stop at it")
            return
        self._index += 1
        nxt = self._waypoints[self._index]
        self.get_logger().info(
            f"waypoint '{waypoint.name}' reached ({distance:.1f} m) -> "
            f"'{nxt.name}' ({nxt.x:.1f}, {nxt.y:.1f})")
        self._publish(nxt)

    def _watch_final_stop(self) -> None:
        # Complete = no more than 5 cm of travel over 2 s (sim) after the
        # hand-over. That is the stop at the final goal, or a safety stop short
        # of it; the log gives the distance left so the two can be told apart.
        if self._completed:
            return
        now = self.get_clock().now()
        if (self._rest_xy is None
                or math.dist(self._rest_xy, self._ego_xy) > 0.05):
            self._rest_xy, self._rest_since = self._ego_xy, now
            return
        if (now - self._rest_since).nanoseconds < 2e9:
            return
        final = self._waypoints[-1]
        self._completed = True
        self._lap_pub.publish(Int32(data=1))
        self.get_logger().info(
            f"lap complete — ego at rest "
            f"{math.hypot(final.x - self._ego_xy[0], final.y - self._ego_xy[1]):.2f} m "
            f"from '{final.name}'")


def main() -> None:
    rclpy.init()
    node = WaypointDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
