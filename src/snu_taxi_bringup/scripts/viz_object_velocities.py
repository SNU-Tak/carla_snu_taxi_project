#!/usr/bin/env python3
"""viz_object_velocities.py — object boxes + velocity arrows for RViz.

Subscribes the planner object stream (ObjectStateArray, map frame — the CARLA
GT relay, every object in the world) and republishes a MarkerArray drawn over
the main 3D view:
  - a wireframe bounding box for EVERY object (ns "obj_bb");
  - an ARROW per moving object (length = 1.5 s of travel, color by speed vs
    the ego cruise reference) plus a TEXT speed label in km/h (ns "obj_vel").
Stationary objects get a box but no arrow/label to keep the view clean.
"""

import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from snu_taxi_interfaces.msg import ObjectStateArray

try:
    from derived_object_msgs.msg import ObjectArray as CarlaObjectArray
except ImportError:  # no CARLA bridge messages installed
    CarlaObjectArray = None


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input-topic",
                   default="/perception/objects")
    p.add_argument("--output-topic",
                   default="/planner/object_velocity_markers")
    p.add_argument("--ref-speed", type=float, default=2.17,
                   help="ego cruise speed [m/s] for the color scale")
    p.add_argument("--min-speed", type=float, default=0.2,
                   help="hide objects slower than this [m/s]")
    p.add_argument("--min-footprint", type=float, default=2.0,
                   help="hide objects with a dx*dy footprint below this [m^2] "
                        "(small props, pedestrians); 0 = show all")
    return p.parse_args()


class VelocityViz(Node):
    def __init__(self, args):
        super().__init__("object_velocity_viz")
        self._args = args
        self._pub = self.create_publisher(
            MarkerArray, args.output_topic, 10)
        self.create_subscription(
            ObjectStateArray, args.input_topic, self._on_objects, 10)
        # id -> (x, y) from the previous message, for the frozen-object filter.
        self._last_pos = {}
        # Sim-only truth reference: CARLA GT objects (map frame, yaw calib 0).
        # Labels become "est(gt)" km/h so a velocity source other than the GT
        # relay can be eyeballed against truth; absent without the bridge.
        self._gt_objects = []
        if CarlaObjectArray is not None:
            self.create_subscription(
                CarlaObjectArray, "/carla/objects", self._on_gt_objects, 10)

    def _on_gt_objects(self, msg):
        self._gt_objects = [
            (o.pose.position.x, o.pose.position.y,
             math.hypot(o.twist.linear.x, o.twist.linear.y))
            for o in msg.objects]

    def _gt_speed_near(self, x, y, radius=2.5):
        best, best_d = None, radius
        for gx, gy, gs in self._gt_objects:
            d = math.hypot(gx - x, gy - y)
            if d < best_d:
                best, best_d = gs, d
        return best

    def _speed_color(self, speed):
        # green ≈ slower than ego, yellow ≈ ego-like, red ≈ faster.
        ratio = speed / max(0.1, self._args.ref_speed)
        if ratio < 0.85:
            return (0.2, 0.9, 0.2)
        if ratio < 1.15:
            return (0.95, 0.85, 0.1)
        return (0.95, 0.25, 0.15)

    def _on_objects(self, msg):
        out = MarkerArray()
        # One DELETEALL per namespace — rviz2 scopes the wipe to the marker's
        # ns, so a single-ns wipe leaves the other namespaces trailing ghosts.
        for ns in ("obj_vel", "obj_label", "obj_bb", "obj_pred"):
            wipe = Marker()
            wipe.header = msg.header
            wipe.ns = ns
            wipe.action = Marker.DELETEALL
            out.markers.append(wipe)

        last_pos = self._last_pos
        self._last_pos = {
            int(o.object_id): (o.x, o.y) for o in msg.objects}

        for obj in msg.objects:
            # Display filter: objects with a tiny footprint (props, pedestrians)
            # are hidden to keep the view clean. Any real vehicle is well
            # above this; set --min-footprint 0 to show everything.
            if obj.dx * obj.dy < self._args.min_footprint:
                continue
            speed = math.hypot(obj.vx, obj.vy)
            moving = speed >= self._args.min_speed
            # Frozen-object filter: an object whose position did not change
            # since the last message while still claiming velocity is a stale
            # sample (it would paint a trail behind every mover), so skip it.
            prev = last_pos.get(int(obj.object_id))
            if (moving and prev is not None
                    and abs(prev[0] - obj.x) < 1e-4
                    and abs(prev[1] - obj.y) < 1e-4):
                continue
            # Static objects keep a neutral cyan; movers reuse the speed color
            # so the box and its arrow always agree.
            r, g, b = self._speed_color(speed) if moving else (0.1, 0.85, 0.95)

            box = Marker()
            box.header = msg.header
            box.ns = "obj_bb"
            box.id = int(obj.object_id)
            box.type = Marker.LINE_LIST
            box.action = Marker.ADD
            box.scale.x = 0.12
            box.color.r, box.color.g, box.color.b = r, g, b
            box.color.a = 0.9
            cy, sy = math.cos(obj.yaw), math.sin(obj.yaw)
            hx, hy, hz = obj.dx * 0.5, obj.dy * 0.5, obj.dz * 0.5
            corners = []
            for cz in (obj.z - hz, obj.z + hz):
                for ox, oy in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)):
                    corners.append((obj.x + ox * cy - oy * sy,
                                    obj.y + ox * sy + oy * cy, cz))
            edges = [(0, 1), (1, 2), (2, 3), (3, 0),
                     (4, 5), (5, 6), (6, 7), (7, 4),
                     (0, 4), (1, 5), (2, 6), (3, 7)]
            for a, bidx in edges:
                for idx in (a, bidx):
                    pt = Point()
                    pt.x, pt.y, pt.z = (float(v) for v in corners[idx])
                    box.points.append(pt)
            out.markers.append(box)

            if not moving:
                continue

            # Constant-velocity horizon: where this object sits over the
            # planner's 10 s rollout window — same assumption the sampler's
            # obstacle prediction uses, so the line previews what the planner
            # will avoid.
            pred = Marker()
            pred.header = msg.header
            pred.ns = "obj_pred"
            pred.id = int(obj.object_id)
            pred.type = Marker.LINE_STRIP
            pred.action = Marker.ADD
            pred.scale.x = 0.08
            pred.color.r, pred.color.g, pred.color.b = r, g, b
            pred.color.a = 0.55
            for step in range(0, 11):
                pt = Point()
                pt.x = float(obj.x + obj.vx * step)
                pt.y = float(obj.y + obj.vy * step)
                pt.z = float(obj.z)
                pred.points.append(pt)
            out.markers.append(pred)

            z = obj.z + obj.dz * 0.5 + 0.3

            arrow = Marker()
            arrow.header = msg.header
            arrow.ns = "obj_vel"
            arrow.id = int(obj.object_id) * 2
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            # Two-point arrow: base at the object, tip 2.25 s downstream
            # (1.5x-ed with the thickness for presentation visibility).
            for (px, py) in ((obj.x, obj.y),
                             (obj.x + obj.vx * 2.25, obj.y + obj.vy * 2.25)):
                pt = Point()
                pt.x, pt.y, pt.z = float(px), float(py), float(z)
                arrow.points.append(pt)
            arrow.scale.x = 0.375  # shaft diameter
            arrow.scale.y = 0.825  # head diameter
            arrow.scale.z = 0.9    # head length
            arrow.color.r, arrow.color.g, arrow.color.b = r, g, b
            arrow.color.a = 0.95
            out.markers.append(arrow)

            text = Marker()
            text.header = msg.header
            # own namespace so rviz can show arrows without the km/h labels
            text.ns = "obj_label"
            text.id = int(obj.object_id) * 2 + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = float(obj.x)
            text.pose.position.y = float(obj.y)
            text.pose.position.z = float(z + 1.4)
            text.scale.z = 1.0
            gt = self._gt_speed_near(obj.x, obj.y)
            text.text = (f"{speed * 3.6:.1f}({gt * 3.6:.1f})"
                         if gt is not None else f"{speed * 3.6:.1f}")
            text.color.r, text.color.g, text.color.b = r, g, b
            text.color.a = 1.0
            out.markers.append(text)

        self._pub.publish(out)


def main():
    args = parse_args()
    rclpy.init(args=None)
    node = VelocityViz(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
