#!/usr/bin/env python3
"""Fill the OpenDRIVE parking lanes around the ego's start with parked cars.

spawn_parked_vehicles:=true runs this once the ego is up:

* corridor: the ego's own driving lane from `--behind` m behind the start to
  `--ahead` m ahead along the route (route_planner's centre route when it is
  up, otherwise the lane topology). Parking lanes are matched to it by road id
  and road s, so both sides of the road count and parallel roads do not.
* slots: every `--slot-length` m along each matched parking lane, each one
  taken with probability `--occupancy`.
* bus stops: slots within `--bus-stop-margin` m (plus half a slot) of a bus stop
  are left free. Stops are the map's `*Stop_Sign*` meshes projected onto the
  nearest parking lane (only those within 6 m of one).

Cars are placed on the lane surface with physics OFF: several parking lanes
sit on 20 %+ grades, where a hand-braked car slides. They stay until this
process is stopped (SIGINT/SIGTERM), then are destroyed.

Note: CARLA's generate_waypoints() never returns parking lanes, so they are
read from map.to_opendrive() and sampled with get_waypoint_xodr().
"""

import argparse
import bisect
import glob
import math
import os
import random
import signal
import sys
import time
import xml.etree.ElementTree as ET
from collections import Counter

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def find_vendored_carla_api():
    candidates = []
    env_path = os.environ.get("CARLA_PYTHONAPI_ROOT")
    if env_path:
        candidates.append(env_path)
    for base in (os.path.abspath(os.path.dirname(__file__)), os.path.abspath(os.getcwd())):
        current = base
        while True:
            candidates.append(os.path.join(current, "vendor", "carla_py310"))
            parent = os.path.dirname(current)
            if parent == current:
                break
            current = parent
    for candidate in candidates:
        if os.path.isdir(os.path.join(candidate, "carla")):
            return candidate
    return None


def import_carla():
    try:
        import carla  # type: ignore
        return carla
    except ImportError:
        carla_root = os.environ.get("CARLA_ROOT", "")
        vendored_api = find_vendored_carla_api()
        python_api = os.path.join(carla_root, "PythonAPI", "carla")
        version_tag = f"cp{sys.version_info.major}{sys.version_info.minor}"
        candidates = sorted(glob.glob(os.path.join(python_api, "dist", f"carla-*-{version_tag}-*.whl")))
        paths = [vendored_api] if vendored_api else candidates[:1]
        paths.extend([os.path.join(python_api, "agents"), python_api])
        for path in paths:
            if path and path not in sys.path:
                sys.path.append(path)
        import carla  # type: ignore
        return carla


carla = import_carla()


def log(msg):
    print(f"[parked] {msg}", flush=True)


def wait_for_ego(world, role_name, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        for actor in world.get_actors():
            if actor.type_id.startswith("vehicle.") and actor.attributes.get("role_name") == role_name:
                return actor
        # A client joining a synchronous world sees no actors until its first
        # snapshot arrives; polling get_actors() alone does not fetch one.
        try:
            world.wait_for_tick(1.0)
        except RuntimeError:
            time.sleep(0.2)
    raise RuntimeError(f"ego vehicle '{role_name}' not found")


def wait_for_route(role_name, timeout):
    """route_planner's centre route (map frame) as [(x, y, z)], or None."""
    class RouteProbe(Node):
        def __init__(self):
            super().__init__("parked_route_probe")
            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.center = None
            self.create_subscription(
                Path, f"/perception/{role_name}/route/center",
                lambda msg: setattr(self, "center", msg), qos)

    rclpy.init(args=None)
    node = RouteProbe()
    end = time.time() + timeout
    try:
        while time.time() < end and node.center is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.center is None or len(node.center.poses) < 2:
            return None
        return [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in node.center.poses]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def parse_vehicle_mix(expr, lib):
    """'id:weight,id:weight,...' -> {blueprint_id: weight}; ids missing from this build are dropped."""
    mix = {}
    for part in expr.split(","):
        part = part.strip()
        if not part:
            continue
        bp_id, _, raw = part.partition(":")
        bp_id = bp_id.strip()
        try:
            weight = float(raw) if raw.strip() else 1.0
        except ValueError:
            log(f"bad weight in '{part}', using 1.0")
            weight = 1.0
        if weight <= 0.0:
            continue
        if not lib.filter(bp_id):
            log(f"blueprint not on this build, skipping: {bp_id}")
            continue
        mix[bp_id] = mix.get(bp_id, 0.0) + weight
    if not mix:
        raise RuntimeError(f"no usable blueprint in '{expr}'")
    return mix


def parking_lanes(world_map):
    """[(road_id, lane_id, s_start, s_end)] of every OpenDRIVE parking lane section."""
    root = ET.fromstring(world_map.to_opendrive())
    lanes = []
    for road in root.iter("road"):
        road_id = int(road.get("id"))
        length = float(road.get("length"))
        sections = road.find("lanes").findall("laneSection")
        for i, section in enumerate(sections):
            s0 = float(section.get("s"))
            s1 = float(sections[i + 1].get("s")) if i + 1 < len(sections) else length
            for lane in section.iter("lane"):
                if (lane.get("type") or "").lower() == "parking":
                    lanes.append((road_id, int(lane.get("id")), s0, s1))
    return lanes


def _closest_step(candidates, ref_yaw):
    """Of next()/previous() branches, the one that turns least."""
    return min(candidates, key=lambda wp: abs((wp.transform.rotation.yaw - ref_yaw + 180.0) % 360.0 - 180.0))


def ego_corridor(world_map, ego_tf, route, ahead, behind, step=1.0):
    """{road_id: (sorted road s list, ego-relative distance list)} along the ego's lane.

    Distance is + ahead of the ego, - behind it.
    """
    samples = []
    ego_wp = world_map.get_waypoint(ego_tf.location, project_to_road=True, lane_type=carla.LaneType.Driving)
    samples.append((ego_wp.road_id, ego_wp.s, 0.0))

    wp, d = ego_wp, 0.0
    while d < behind + step:
        prev = wp.previous(step)
        if not prev:
            break
        wp = _closest_step(prev, wp.transform.rotation.yaw)
        d += step
        samples.append((wp.road_id, wp.s, -d))

    if route:
        # Map frame -> CARLA (y flipped). Walk the route from its point nearest the ego.
        pts = [(x, -y, z) for x, y, z in route]
        i0 = min(range(len(pts)), key=lambda i: (pts[i][0] - ego_tf.location.x) ** 2 + (pts[i][1] - ego_tf.location.y) ** 2)
        d = 0.0
        for (ax, ay, az), (bx, by, bz) in zip(pts[i0:-1], pts[i0 + 1:]):
            seg = math.hypot(bx - ax, by - ay)
            n = max(1, int(seg / step))
            for k in range(1, n + 1):
                t = k / n
                loc = carla.Location(x=ax + t * (bx - ax), y=ay + t * (by - ay), z=az + t * (bz - az))
                w = world_map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
                samples.append((w.road_id, w.s, d + t * seg))
            d += seg
            if d > ahead + step:
                break
    else:
        wp, d = ego_wp, 0.0
        while d < ahead + step:
            nxt = wp.next(step)
            if not nxt:
                break
            wp = _closest_step(nxt, wp.transform.rotation.yaw)
            d += step
            samples.append((wp.road_id, wp.s, d))

    corridor = {}
    for road_id, s, dist in samples:
        corridor.setdefault(road_id, []).append((s, dist))
    return {r: ([s for s, _ in sorted(v)], [d for _, d in sorted(v)]) for r, v in corridor.items()}


def corridor_distance(corridor, road_id, s, tol=1.5):
    """Ego-relative distance of road s on road_id, or None when the corridor does not pass there."""
    entry = corridor.get(road_id)
    if entry is None:
        return None
    ss, ds = entry
    i = bisect.bisect_left(ss, s)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(ss) and abs(ss[j] - s) <= tol and (best is None or abs(ss[j] - s) < abs(ss[best] - s)):
            best = j
    return None if best is None else ds[best]


def bus_stops(world, world_map, max_dist=6.0):
    """[(road_id, lane_id, s, name)] of bus stop signs projected onto their parking lane."""
    stops = []
    for obj in world.get_environment_objects(carla.CityObjectLabel.Any):
        if "stop_sign" not in obj.name.lower():
            continue
        loc = obj.bounding_box.location
        wp = world_map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Parking)
        if wp is None or wp.lane_type != carla.LaneType.Parking:
            continue
        if math.hypot(loc.x - wp.transform.location.x, loc.y - wp.transform.location.y) > max_dist:
            continue
        stops.append((wp.road_id, wp.lane_id, wp.s, obj.name))
    return stops


def plan_slots(world_map, corridor, lanes, stops, args, rng):
    """[(road, lane, s, ego-relative distance)] chosen for spawning."""
    half = 0.5 * args.slot_length
    stop_keep_out = args.bus_stop_margin + half
    slots, skipped_stop = [], 0
    for road_id, lane_id, s0, s1 in lanes:
        s = s0 + half
        while s <= s1 - half:
            d = corridor_distance(corridor, road_id, s)
            if d is not None and -args.behind <= d <= args.ahead:
                if any(r == road_id and ln == lane_id and abs(s - ss) < stop_keep_out for r, ln, ss, _ in stops):
                    skipped_stop += 1
                elif rng.random() < args.occupancy:
                    slots.append((road_id, lane_id, s, d))
            s += args.slot_length
    return slots, skipped_stop


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--role-name", default="ego_vehicle")
    parser.add_argument("--ahead", type=float, default=150.0, help="corridor length ahead of the ego start [m]")
    parser.add_argument("--behind", type=float, default=20.0, help="corridor length behind the ego start [m]")
    parser.add_argument("--occupancy", type=float, default=0.9, help="probability a parking slot is filled")
    parser.add_argument("--slot-length", type=float, default=6.5, help="parking slot pitch along the lane [m]")
    parser.add_argument("--bus-stop-margin", type=float, default=10.0,
                        help="keep slots this far (+ half a slot) from a bus stop along the lane [m]")
    parser.add_argument("--route-timeout", type=float, default=6.0,
                        help="wait this long for the route_planner route [s]; lane topology otherwise")
    parser.add_argument("--min-actor-clearance", type=float, default=4.0,
                        help="skip a slot with another vehicle (e.g. the ego) closer than this [m]")
    parser.add_argument("--vehicle-mix", default="vehicle.tesla.model3:4,vehicle.toyota.prius:2,"
                        "vehicle.nissan.patrol_2021:2,vehicle.mercedes.coupe_2020:1,vehicle.audi.a2:1")
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    rng = random.Random(args.seed)
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    world_map = world.get_map()
    lib = world.get_blueprint_library()
    mix = parse_vehicle_mix(args.vehicle_mix, lib)
    mix_ids, mix_w = list(mix), [mix[k] for k in mix]
    # Short cars to retry with when the drawn body does not fit a slot.
    fallback = [b for b in ("vehicle.audi.a2", "vehicle.tesla.model3") if lib.filter(b)]

    ego = wait_for_ego(world, args.role_name, max(args.timeout, 60.0))
    ego_tf = ego.get_transform()
    route = wait_for_route(args.role_name, args.route_timeout)
    corridor = ego_corridor(world_map, ego_tf, route, args.ahead, args.behind)
    lanes = parking_lanes(world_map)
    stops = bus_stops(world, world_map)
    slots, skipped_stop = plan_slots(world_map, corridor, lanes, stops, args, rng)
    log(f"ego=({ego_tf.location.x:.1f}, {-ego_tf.location.y:.1f}) map; corridor -{args.behind:.0f}..+{args.ahead:.0f} m "
        f"via {'route' if route else 'lane topology'} over roads {sorted(corridor)}")
    log(f"{len(lanes)} parking lanes in the map; bus stops kept free: "
        + (", ".join(f"{n} (road {r} lane {ln} s={s:.0f})" for r, ln, s, n in stops) or "none"))
    log(f"{len(slots)} slots drawn at occupancy {args.occupancy:.2f} ({skipped_stop} left free at bus stops)")

    spawned = []
    stopping = False

    def on_signal(signum, frame):
        del signum, frame
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    try:
        others = [a for a in world.get_actors().filter("vehicle.*")]
        failed = Counter()
        for k, (road_id, lane_id, s, d) in enumerate(slots, start=1):
            wp = world_map.get_waypoint_xodr(road_id, lane_id, s)
            if wp is None:
                failed["no waypoint"] += 1
                continue
            tf = carla.Transform(wp.transform.location + carla.Location(z=0.05), wp.transform.rotation)
            if any(a.get_location().distance(tf.location) < args.min_actor_clearance for a in others):
                failed["near another vehicle"] += 1
                continue
            actor = None
            for bp_id in [rng.choices(mix_ids, mix_w)[0]] + fallback:
                bp = lib.find(bp_id)
                if bp.has_attribute("role_name"):
                    bp.set_attribute("role_name", f"parked_r{road_id}l{lane_id}_{k}")
                actor = world.try_spawn_actor(bp, tf)
                if actor is not None:
                    break
            if actor is None:
                failed["collision with the scene"] += 1
                continue
            actor.set_simulate_physics(False)
            spawned.append(actor)
        per_lane = Counter(a.attributes["role_name"].split("_")[1] for a in spawned)
        log(f"spawned {len(spawned)} / {len(slots)}; per lane {dict(per_lane)}; not placed {dict(failed)}")
        log("blueprints: " + ", ".join(f"{b} x{n}" for b, n in Counter(a.type_id for a in spawned).most_common()))

        while not stopping:
            time.sleep(0.5)
    finally:
        for actor in spawned:
            try:
                actor.destroy()
            except RuntimeError:
                pass
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"[parked] error: {exc}", file=sys.stderr, flush=True)
        sys.exit(1)
