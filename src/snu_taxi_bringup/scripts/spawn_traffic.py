#!/usr/bin/env python3
"""spawn_traffic.py — mixed stationary/moving traffic around the ego.

Spawns a moderate number of vehicles on driving lanes near the ego: a
configurable fraction drives on autopilot (CARLA Traffic Manager) at roughly
the ego's cruise speed, the rest sit still (brake + handbrake). All of them
are normal CARLA actors, so they flow into the GT pipeline
(/carla/objects → object_detection_node → /perception/objects with
vx/vy/yaw_rate) — no planner changes needed.

Keeps running so it can clean up: Ctrl-C / launch teardown destroys the
spawned actors and disables their autopilot.
"""

import argparse
import glob
import math
import os
import random
import sys
import time
from collections import Counter


def import_carla():
    """Import the CARLA Python API without a hard-coded install path.

    Order: whatever is already importable (the launch passes PYTHONPATH), the
    user site-packages (the launch sets PYTHONNOUSERSITE=1 for its children),
    the paths the launch resolved (SNU_TAXI_CARLA_PYTHONPATH), then
    $CARLA_PYTHONAPI_ROOT (a folder holding carla/) and
    $CARLA_ROOT/PythonAPI/carla (dist/*.whl or *.egg, or the source tree).
    """
    try:
        import carla  # type: ignore
        return carla
    except ImportError:
        pass
    candidates = []
    try:
        import site
        candidates.append(site.getusersitepackages())
    except Exception:
        pass
    candidates += [p for p in os.environ.get("SNU_TAXI_CARLA_PYTHONPATH", "").split(":") if p]
    api_root = os.environ.get("CARLA_PYTHONAPI_ROOT")
    if api_root:
        candidates.append(api_root)
    carla_root = os.environ.get("CARLA_ROOT")
    if carla_root:
        python_api = os.path.join(carla_root, "PythonAPI", "carla")
        version_tag = f"cp{sys.version_info.major}{sys.version_info.minor}"
        dist = os.path.join(python_api, "dist")
        candidates += sorted(glob.glob(os.path.join(dist, f"carla-*-{version_tag}-*.whl")))[:1]
        candidates += sorted(glob.glob(os.path.join(dist, "carla-*py3*.egg")))[:1]
        candidates += [python_api, os.path.join(python_api, "agents")]
    for path in candidates:
        if path and path not in sys.path:
            sys.path.append(path)
    try:
        import carla  # type: ignore
        return carla
    except ImportError as exc:
        raise ImportError(
            "carla Python API not found. Install the carla 0.9.16 wheel "
            "(pip install carla==0.9.16 or the wheel under "
            "$CARLA_ROOT/PythonAPI/carla/dist), or set CARLA_ROOT / "
            "CARLA_PYTHONAPI_ROOT.") from exc


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="localhost")
    p.add_argument("--port", type=int, default=2000)
    p.add_argument("--role-name", default="ego_vehicle")
    p.add_argument("--count", type=int, default=8,
                   help="total vehicles to spawn")
    p.add_argument("--moving-fraction", type=float, default=0.5,
                   help="fraction that drives (rest parked in-lane)")
    p.add_argument("--speed-kmh", type=float, default=8.0,
                   help="driving target speed [km/h] (~ego cruise)")
    p.add_argument("--fast-fraction", type=float, default=0.5,
                   help="fraction of the DRIVING vehicles that go faster")
    p.add_argument("--fast-factor", type=float, default=1.4,
                   help="speed multiplier for the fast group")
    p.add_argument("--slow-fraction", type=float, default=0.25,
                   help="fraction of the DRIVING vehicles that go slower")
    p.add_argument("--slow-factor", type=float, default=0.6,
                   help="speed multiplier for the slow group")
    p.add_argument("--radius", type=float, default=150.0,
                   help="spawn within this distance of the ego [m]")
    p.add_argument("--min-ego-gap", type=float, default=25.0,
                   help="keep spawns at least this far from the ego [m]")
    p.add_argument("--relocate-min-ego-gap", type=float, default=None,
                   help="min distance from ego [m] when a stuck mover is "
                        "teleported to a fresh spot; defaults to --min-ego-gap. "
                        "Set >= the perception horizon (60 m) so relocated "
                        "cars enter sensing range instead of popping up "
                        "inside it")
    p.add_argument("--min-gap", type=float, default=12.0,
                   help="min spacing between spawned/existing vehicles [m]")
    p.add_argument("--center", type=float, nargs=2, metavar=("X", "Y"),
                   default=None,
                   help="map-frame spawn center (inspect_map_point.py x/y) "
                        "used INSTEAD of the ego: no ego is waited for, and "
                        "--radius / --min-ego-gap / --relocate-min-ego-gap "
                        "are measured from here. For scene building without "
                        "the stack; an ego that exists is still yielded to")
    p.add_argument("--seed", type=int, default=11)
    p.add_argument(
        "--vehicle-mix",
        # Campus mix: custom SNU buses : cars/SUVs = 2 : 1. Blueprints this
        # build lacks (the vehicle.snu.bus_* ones before the v2 package) are
        # dropped with a warning and the rest keep their relative weights.
        # The bringup default lives in config/carla_scene_params.yaml.
        default="vehicle.snu.bus_5511:4,vehicle.snu.bus_5513:4,vehicle.snu.bus_5516:4,"
                "vehicle.snu.bus_gwanak02:4,vehicle.snu.shuttle:4,vehicle.tesla.model3:4,"
                "vehicle.toyota.prius:2,vehicle.nissan.patrol_2021:2,"
                "vehicle.mercedes.coupe_2020:1,vehicle.audi.a2:1",
        help="weighted blueprint mix, 'id:weight,id:weight,...'")
    p.add_argument(
        "--parked-vehicle-mix", default="",
        # Empty = the stationary share draws from --vehicle-mix too. A body
        # that should only stand still (never drive) goes in this one instead.
        help="weighted mix for the STATIONARY share only, same syntax; "
             "empty means --vehicle-mix for both")
    p.add_argument(
        "--middle-lanes-only", default="false",
        help="true: movers spawn, overtake into and (where a junction offers "
             "a choice) exit onto only lanes with a same-direction Driving "
             "lane on both sides -- never the leftmost/rightmost lane. "
             "Stationary traffic may still use the outer lanes. A lane that "
             "turns outer past a merge or a forced junction exit is still "
             "driven.")
    args = p.parse_args()
    args.middle_lanes_only = (
        str(args.middle_lanes_only).strip().lower() in ("1", "true", "yes", "on"))
    return args


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def adjacent_driving(carla, wp, side):
    """Same-direction Driving lane across <=2.5 m of NONE/marking strips
    (some maps separate parallel lanes with ~1 m NONE lanes). side 0 =
    left, 1 = right."""
    cur = wp
    crossed = 0.0
    for _ in range(4):
        nxt = cur.get_left_lane() if side == 0 else cur.get_right_lane()
        if nxt is None:
            return None
        if (nxt.lane_id > 0) != (wp.lane_id > 0):
            return None
        if nxt.lane_type == carla.LaneType.Driving:
            return nxt
        if str(nxt.lane_type) not in ("NONE", "Bidirectional"):
            return None
        crossed += max(0.0, nxt.lane_width)
        if crossed > 2.5:
            return None
        cur = nxt
    return None


def is_middle_lane(carla, wp):
    """Neither the leftmost nor the rightmost lane of its direction.

    Looks past the IMMEDIATE neighbours, across ~1 m NONE strips, with the
    same rule the follower overtakes by -- otherwise a lane with a real
    parallel lane one strip over counts as outer.
    """
    return (wp is not None and not wp.is_junction
            and adjacent_driving(carla, wp, 0) is not None
            and adjacent_driving(carla, wp, 1) is not None)


class Footprint:
    """One vehicle's 2D oriented bounding box for one tick (CARLA world
    frame). Every distance rule below works on these boxes: the fleet mixes
    small cars and buses, so centre distances with a fixed car length (the old
    4.5 m bumper offset, 2 m centre corridor) misjudged most pairs -- a long
    vehicle rear-ended a stopped, turned ego whose centre sat off its path."""

    __slots__ = ("actor", "id", "type_id", "is_ego", "x", "y", "c", "s",
                 "hx", "hy", "speed")

    def __init__(self, actor, ego_role):
        self.actor = actor
        self.id = actor.id
        self.type_id = actor.type_id
        self.is_ego = actor.attributes.get("role_name") == ego_role
        tf = actor.get_transform()
        yaw = math.radians(tf.rotation.yaw)
        self.c, self.s = math.cos(yaw), math.sin(yaw)
        try:
            bb = actor.bounding_box
            bx, by = bb.location.x, bb.location.y
            self.hx, self.hy = bb.extent.x, bb.extent.y
        except (AttributeError, RuntimeError):
            bx = by = 0.0
            self.hx, self.hy = 2.3, 1.0
        # box centre = actor origin + rotated box offset
        self.x = tf.location.x + self.c * bx - self.s * by
        self.y = tf.location.y + self.s * bx + self.c * by
        vel = actor.get_velocity()
        self.speed = math.hypot(vel.x, vel.y)

    def corners(self):
        # polygon order (counter-clockwise)
        out = []
        for fx, fy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            out.append((self.x + self.c * fx * self.hx - self.s * fy * self.hy,
                        self.y + self.s * fx * self.hx + self.c * fy * self.hy))
        return out


def footprints(vehicles, ego_role):
    out = {}
    for a in vehicles:
        try:
            out[a.id] = Footprint(a, ego_role)
        except RuntimeError:
            pass  # destroyed between get_actors() and now
    return out


def _clip_lat(poly, sign, w):
    # Sutherland-Hodgman against sign * lat <= w; points are (fwd, lat)
    out = []
    n = len(poly)
    for i in range(n):
        f1, l1 = poly[i]
        f2, l2 = poly[(i + 1) % n]
        in1, in2 = sign * l1 <= w, sign * l2 <= w
        if in1:
            out.append((f1, l1))
        if in1 != in2:
            t = (w - sign * l1) / (sign * (l2 - l1))
            out.append((f1 + t * (f2 - f1), l1 + t * (l2 - l1)))
    return out


def strip_span(fp, ox, oy, c, s, half_w):
    """Where footprint `fp` crosses the strip |lat| < half_w of the frame at
    (ox, oy) heading (c, s): (fwd_min, fwd_max), or None if it misses."""
    poly = []
    for px, py in fp.corners():
        dx, dy = px - ox, py - oy
        poly.append((c * dx + s * dy, -s * dx + c * dy))
    poly = _clip_lat(_clip_lat(poly, 1.0, half_w), -1.0, half_w)
    if not poly:
        return None
    fw = [p[0] for p in poly]
    return min(fw), max(fw)


def box_gap(a, b):
    """Separating-axis gap between two footprints [m]; <= 0 means overlap.
    A lower bound of the true distance (exact along the box axes)."""
    ca, cb = a.corners(), b.corners()
    best = -1e9
    for ux, uy in ((a.c, a.s), (-a.s, a.c), (b.c, b.s), (-b.s, b.c)):
        pa = [x * ux + y * uy for x, y in ca]
        pb = [x * ux + y * uy for x, y in cb]
        best = max(best, min(pb) - max(pa), min(pa) - max(pb))
    return best


class LaneFollower:
    """Minimal lane-keeping cruise controller for one traffic vehicle.

    CARLA's Traffic Manager cannot be used here: in synchronous mode the TM
    only updates when ticked by the client that OWNS it, and in this stack the
    ros-bridge is the tick master in a different process — autopilot vehicles
    freeze. This follower runs client-side off wait_for_tick() instead: pick
    the next lane waypoint (straightest branch at junctions), P-steer toward
    it, P-throttle to the target speed, and brake for any vehicle box ahead in
    its path strip.
    """

    LOOKAHEAD = 12.0     # bumper gap at which a lead starts to count [m]
    CAUTION_MARGIN = 0.8  # path strip = my half width + this (lead following)
    BODY_MARGIN = 0.25    # my half width + this = boxes I would touch
    PATH_STEP = 1.5       # lane path sampling [m]
    NEAR_FRONT = 2.0      # up to here past my bumper: straight strip
    ONCOMING_MARGIN = 0.1  # oncoming boxes count only inside my half width + this

    def __init__(self, carla, cmap, vehicle, target_speed_ms,
                 middle_lanes_only=False):
        self._carla = carla
        self._middle_only = middle_lanes_only
        self._exit_middle = {}     # junction lane key -> exits onto a middle lane
        self._map = cmap
        self.vehicle = vehicle
        self.v_target = target_speed_ms
        self._block_s = 0.0        # accumulated held-below-target time [s]
        self._standoff_s = 0.0     # mutual-standstill time behind a STOPPED lead
        self._ot_side = None       # None | 0(left) | 1(right) while overtaking
        self._ot_ticks = 0         # overtake countdown (safety timeout)
        self._ot_from = None       # (road, section, lane) we started from
        self._jhold_s = 0.0        # junction-yield hold time [s]
        self.state = "start"       # last decision, for the stuck log lines
        self._backoff = None       # (x, y, ticks left) while reversing
        self._backoff_end = None   # where the last back-off ended
        self.backoff_tries = 0     # back-offs since last driving on 30 m
        # Long, heavy bodies (the 11-12 m SNU buses) stall on the campus hills
        # at the cars' 0.55 throttle cap (measured 2026-11-17: bus_5511 0.0 m/s
        # uphill on road 13 at 0.55, 4.9 m/s at 1.0). They get the full pedal
        # and an integral term that builds the throttle a grade needs.
        try:
            heavy = vehicle.bounding_box.extent.x > 4.0
        except RuntimeError:
            heavy = False
        self._thr_cap = 1.0 if heavy else 0.55
        self._thr_ki = 0.03 if heavy else 0.0   # per tick, per m/s of error
        self._thr_i = 0.0

    def _throttle(self, base, kp, err):
        """P throttle around `base`, plus (heavy vehicles) an integral that
        holds the grade feedforward; clipped to this vehicle's cap."""
        if self._thr_ki > 0.0:
            self._thr_i = max(0.0, min(self._thr_cap,
                                       self._thr_i + self._thr_ki * err))
        return max(0.0, min(self._thr_cap, base + kp * err + self._thr_i))

    def backing_off(self):
        return self._backoff is not None

    def start_backoff(self, dist):
        """Reverse `dist` m (watchdog: stuck against the ego, or pinned)
        -- freeing itself beats vanishing in the ego's view."""
        if self._backoff is None:
            loc = self.vehicle.get_transform().location
            # ticks budget ~1 m/s reversing at 20 Hz, plus margin
            self._backoff = (loc.x, loc.y, int(20 * (dist + 3.0)), dist)
            self.backoff_tries += 1

    def _adjacent_driving(self, wp, side):
        return adjacent_driving(self._carla, wp, side)

    def _exits_to_middle(self, cand):
        """Does the lane `cand` sits on leave its junction onto a middle lane?"""
        if not cand.is_junction:
            return is_middle_lane(self._carla, cand)
        key = (cand.road_id, cand.section_id, cand.lane_id)
        if key not in self._exit_middle:
            cur, ok = cand, False
            for _ in range(40):  # 40 x 2 m: longer than any junction
                nxts = cur.next(2.0)
                if not nxts:
                    break
                cur = nxts[0]
                if not cur.is_junction:
                    ok = is_middle_lane(self._carla, cur)
                    break
            self._exit_middle[key] = ok
        return self._exit_middle[key]

    def _others(self, me, fps):
        """Every footprint except mine."""
        for fp in fps.values():
            if fp.id == me.id:
                continue
            yield fp

    def _path(self, wp, yaw, length):
        """Lane path ahead of my centre, following the branch I steer into
        (same choice as _pick_next): [(arc length, x, y, cos, sin)]."""
        out = []
        cur, h, s = wp, yaw, 0.0
        while cur is not None and s < length:
            nxt = self._pick_next(cur, h, self.PATH_STEP)
            if nxt is None:
                break
            s += self.PATH_STEP
            loc = nxt.transform.location
            h = math.radians(nxt.transform.rotation.yaw)
            out.append((s, loc.x, loc.y, math.cos(h), math.sin(h)))
            cur = nxt
        return out

    def _ahead(self, me, fps, half_w, horizon, path=None):
        """Nearest box I would run into within `horizon` past my front
        bumper: (gap, footprint) or (None, None); gap < 0 = it already
        overlaps my front. Right at the bumper (NEAR_FRONT) the strip is
        straight along my heading; beyond that it follows the lane `path`,
        so a box inside a turn's arc counts -- a straight strip missed the
        stopped, angled ego's rear corner while a truck turned into the
        band past it (2026-10-14 live run, 3 contacts). Without a path the
        straight strip covers the whole horizon."""
        best_gap, best = None, None
        reach = me.hx + horizon
        half_step = self.PATH_STEP / 2
        for fp in self._others(me, fps):
            if math.hypot(fp.x - me.x, fp.y - me.y) > reach + fp.hx + fp.hy:
                continue
            # Oncoming traffic in its own lane is not a lead. The caution strip
            # (half width + 0.8 m) of a 3.2 m bus reaches 0.5 m into the
            # opposite lane, so two buses meeting on the campus' 3.5 m two-way
            # roads braked for each other forever (2026-11-17). Against an
            # oncoming box only my body width counts.
            hw = half_w
            if me.c * fp.c + me.s * fp.s < -0.7:
                hw = min(half_w, me.hy + self.ONCOMING_MARGIN)
            gap = None
            span = strip_span(fp, me.x, me.y, me.c, me.s, hw)
            if span is not None:
                fmin, fmax = span
                straight_end = (me.hx + self.NEAR_FRONT) if path else reach
                if fmax >= me.hx - 0.5 and fmin <= straight_end:
                    gap = fmin - me.hx
            if gap is None and path:
                for s_k, x, y, c, s in path:
                    if s_k < me.hx:
                        continue  # still alongside my own body
                    if s_k - half_step > reach:
                        break
                    sp = strip_span(fp, x, y, c, s, hw)
                    if (sp is not None and sp[0] <= half_step
                            and sp[1] >= -half_step):
                        gap = max(0.0, s_k - half_step - me.hx)
                        break
            if gap is not None and gap <= horizon and (
                    best_gap is None or gap < best_gap):
                best_gap, best = gap, fp
        return best_gap, best

    def _rear_clear(self, me, fps):
        """Nothing within 2 m behind my rear end."""
        rear = min(me.c * (px - me.x) + me.s * (py - me.y)
                   for px, py in me.corners())
        for fp in self._others(me, fps):
            sp = strip_span(fp, me.x, me.y, me.c, me.s, me.hy + 0.3)
            if sp is not None and sp[1] > rear - 2.0 and sp[0] < rear + 0.5:
                return False
        return True

    def _lane_clear(self, lane_wp, me, fps):
        """No vehicle box on the candidate lane from 25 m behind to 20 m
        ahead of me (rear 6 m was not enough: a fast follower caught up
        during an 8 s overtake -- field-observed side crash 2026-07-28)."""
        tfw = lane_wp.transform
        yaw = math.radians(tfw.rotation.yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        for fp in self._others(me, fps):
            if math.hypot(fp.x - me.x, fp.y - me.y) > 25.0 + fp.hx + me.hx:
                continue
            span = strip_span(fp, tfw.location.x, tfw.location.y, c, s,
                              me.hy + 0.5)
            if span is not None and span[1] > -25.0 and span[0] < 20.0:
                return False
        return True

    def _in_junction(self, fp):
        """Is any of the box's centre / front / rear axis points inside a
        junction? (A long vehicle's centre can be outside while its nose is
        already in.) -> the junction, or None."""
        for k in (0.0, 1.0, -1.0):
            loc = self._carla.Location(x=fp.x + fp.c * k * fp.hx,
                                       y=fp.y + fp.s * k * fp.hx)
            w = self._map.get_waypoint(loc)
            if w is not None and w.is_junction:
                return w.get_junction() or True
        return None

    def _steer_to(self, tf, yaw, target_loc):
        bearing = math.atan2(target_loc.y - tf.location.y,
                             target_loc.x - tf.location.x)
        return max(-0.7, min(0.7, 1.5 * wrap_pi(bearing - yaw)))

    def _pick_next(self, wp, yaw, dist):
        nxts = wp.next(dist)
        best, best_d = None, (True, 1e9)
        for cand in nxts or []:
            cy = math.radians(cand.transform.rotation.yaw)
            # A branch that ends on a middle lane beats a straighter one that
            # ends on an outer lane; a single successor is taken as is.
            outer = (self._middle_only and len(nxts) > 1
                     and not self._exits_to_middle(cand))
            d = (outer, abs(wrap_pi(cy - yaw)))
            if d < best_d:
                best, best_d = cand, d
        return best

    def step(self, fps, moved_ids=None):
        v = self.vehicle
        me = fps.get(v.id)
        if me is None:
            return
        tf = v.get_transform()
        yaw = math.radians(tf.rotation.yaw)
        speed = me.speed
        wp = self._map.get_waypoint(tf.location)
        body_w = me.hy + self.BODY_MARGIN

        # ── Back-off (started by the watchdog): straight reverse until the
        # distance, its time budget, or something behind; then brake and
        # drive on as usual.
        if self._backoff is not None:
            x0, y0, left, dist = self._backoff
            moved = math.hypot(tf.location.x - x0, tf.location.y - y0)
            if left <= 0 or moved >= dist or not self._rear_clear(me, fps):
                self._backoff = None
                self._backoff_end = (tf.location.x, tf.location.y)
                self._standoff_s = self._block_s = 0.0
                self.state = f"backed off {moved:.1f} m"
                v.apply_control(self._carla.VehicleControl(
                    throttle=0.0, brake=1.0))
                return
            self._backoff = (x0, y0, left - 1, dist)
            self.state = "backing off"
            v.apply_control(self._carla.VehicleControl(
                throttle=0.35, brake=0.0, steer=0.0, reverse=True))
            return
        if (self._backoff_end is not None
                and math.hypot(tf.location.x - self._backoff_end[0],
                               tf.location.y - self._backoff_end[1]) > 30.0):
            self.backoff_tries = 0   # drove on: a later jam starts afresh
            self._backoff_end = None

        # ── Overtake in progress: move exactly ONE lane over. The target is
        # pinned by identity — while still snapped to the ORIGIN lane we steer
        # toward its adjacent lane; the moment the snap lands on a DIFFERENT
        # lane (= the target) we settle onto THAT lane's centerline and stop.
        # (Re-deriving "adjacent of wherever I'm snapped now" walked one more
        # lane over after every snap change — vehicles cut across 3–4 lanes.)
        if self._ot_side is not None and wp is not None:
            self._ot_ticks -= 1
            cur_key = (wp.road_id, wp.section_id, wp.lane_id)
            on_origin = (cur_key == self._ot_from)
            if not on_origin:
                # Snapped onto the new lane: settle, then finish.
                lat_err = math.hypot(
                    tf.location.x - wp.transform.location.x,
                    tf.location.y - wp.transform.location.y)
                if lat_err < 0.6 or self._ot_ticks <= 0:
                    self._ot_side = None
                    self._ot_from = None
                ref = self._pick_next(wp, yaw, 5.0) or wp
            else:
                nbr = self._adjacent_driving(wp, self._ot_side)
                if nbr is None or self._ot_ticks <= 0:
                    self._ot_side = None
                    self._ot_from = None
                    ref = None
                else:
                    ref = self._pick_next(nbr, yaw, 5.0) or nbr
            if self._ot_side is not None and ref is not None:
                steer = self._steer_to(tf, yaw, ref.transform.location)
                # Only brake for the truly imminent while cutting over — the
                # blocker we are passing stays in the path strip for a while.
                gap, blk = self._ahead(me, fps, body_w, 1.0)  # bumper only
                self.state = (f"overtaking, braking for {blk.id} at {gap:.1f} m"
                              if gap is not None else "overtaking")
                if gap is not None:
                    v.apply_control(self._carla.VehicleControl(
                        throttle=0.0, brake=0.8, steer=steer))
                else:
                    err = self.v_target - speed
                    v.apply_control(self._carla.VehicleControl(
                        throttle=self._throttle(0.25, 0.25, err),
                        brake=0.0, steer=steer))
                return

        # ── Normal lane keeping ───────────────────────────────────────────
        steer = 0.0
        if wp is not None:
            ref = self._pick_next(wp, yaw, 5.0)
            if ref is not None:
                steer = self._steer_to(tf, yaw, ref.transform.location)

        # ── Lead: nearest box on my path within LOOKAHEAD ─────────────────
        path = (self._path(wp, yaw, me.hx + self.LOOKAHEAD + self.PATH_STEP)
                if wp is not None else None)
        lead_gap, lead = self._ahead(me, fps, me.hy + self.CAUTION_MARGIN,
                                     self.LOOKAHEAD, path)
        lead_speed = lead.speed if lead is not None else 0.0
        lead_is_ego = lead is not None and lead.is_ego

        # ── Junction mutual exclusion (2026-07-28). The straight forward
        # strip cannot see CROSSING traffic, so two movers meeting at a
        # junction T-boned and the wreck blocked the road (field-observed).
        # Rule: whoever is already INSIDE the junction has right of way;
        # among simultaneous approachers the lower actor id enters first.
        # A hold releases after 15 s (something parked inside — the standoff
        # breaker / creep logic deals with that, not this gate). Distances
        # are box gaps (10 / 20 m ~ the old 15 / 25 m centre distances for
        # 4.5 m cars).
        if wp is not None and wp.is_junction:
            # inside-inside: yield to a lower-id mover in the same junction
            # (approach-only exclusion left simultaneous / far entries
            # colliding inside -- field-observed 2026-07-28)
            jn_me = wp.get_junction()
            jhold = False
            for other in self._others(me, fps):
                if other.id >= v.id or other.speed < 0.2:
                    continue   # stopped boxes inside: creep / strip logic
                if (math.hypot(other.x - me.x, other.y - me.y)
                        > 10.0 + me.hx + other.hx + 3.0
                        or box_gap(me, other) > 10.0):
                    continue
                ojn = self._in_junction(other)
                if ojn is not None and (jn_me is None or ojn is True
                                        or ojn.id == jn_me.id):
                    jhold = True
                    break
            if jhold:
                self._jhold_s += 0.1
            else:
                self._jhold_s = 0.0
            if jhold and self._jhold_s < 15.0:
                self.state = f"junction: yielding inside to {other.id}"
                v.apply_control(self._carla.VehicleControl(
                    throttle=0.0, brake=0.8))
                return
        elif wp is not None:
            front = self._carla.Location(x=me.x + me.c * me.hx,
                                         y=me.y + me.s * me.hx)
            wf = self._map.get_waypoint(front)
            nxt_j = wf.next(8.0) if wf is not None else None
            if nxt_j and nxt_j[0].is_junction:
                jn = nxt_j[0].get_junction()
                jid = jn.id if jn is not None else -1
                jhold = False
                for other in self._others(me, fps):
                    if (math.hypot(other.x - me.x, other.y - me.y)
                            > 20.0 + me.hx + other.hx + 3.0
                            or box_gap(me, other) > 20.0):
                        continue
                    ojn = self._in_junction(other)
                    if ojn is not None:
                        if jid < 0 or ojn is True or ojn.id == jid:
                            jhold = True
                            break
                    elif other.id < v.id:
                        ofront = self._carla.Location(
                            x=other.x + other.c * other.hx,
                            y=other.y + other.s * other.hx)
                        ow = self._map.get_waypoint(ofront)
                        onxt = ow.next(8.0) if ow is not None else None
                        if onxt and onxt[0].is_junction:
                            jhold = True
                            break
                if jhold:
                    self._jhold_s += 0.1
                else:
                    self._jhold_s = 0.0
                if jhold and self._jhold_s < 15.0:
                    self.state = f"junction: yielding before entry to {other.id}"
                    v.apply_control(self._carla.VehicleControl(
                        throttle=0.0, brake=0.8))
                    return
            else:
                self._jhold_s = 0.0

        if lead is not None:
            # ── Standoff breaker: a lead that is STOPPED and never moves
            # (typically the ego waiting mid-junction, or the chain behind
            # it) held us forever — the yield logic has no notion of "he is
            # not going anywhere, go around". After 8 s of mutual standstill,
            # creep past at low speed IF the lead's box stays out of my body
            # strip (it is only in the wider caution strip). Against a car
            # that has driven before, no creep: both creeping converge on
            # each other (field-observed 2026-07-28, 3.9 -> 2.5 m in 80 s at
            # a junction).
            if lead_speed < 0.3 and speed < 0.3:
                self._standoff_s += 0.1
            elif lead_speed > 0.6 or speed > 0.6:
                self._standoff_s = 0.0
            lead_ever_moved = (moved_ids is not None
                               and lead.id in moved_ids)
            body_span = strip_span(lead, me.x, me.y, me.c, me.s, body_w)
            body_clear = (body_span is None or body_span[1] < me.hx - 0.5
                          or body_span[0] > me.hx + 18.0)
            can_creep = body_clear and (lead_is_ego or not lead_ever_moved)
            if self._standoff_s > 8.0 and can_creep:
                gap_body, _ = self._ahead(me, fps, body_w, 1.5, path)
                if gap_body is None:
                    self.state = f"creeping past stopped {lead.id}"
                    err = 0.6 - speed
                    v.apply_control(self._carla.VehicleControl(
                        throttle=(max(0.0, min(0.35, 0.2 + 0.3 * err))
                                  if self._thr_ki == 0.0 else self._throttle(0.2, 0.3, err)),
                        brake=0.0, steer=steer))
                    return
            # Overtake DESIRE accumulates the whole time the leader holds us
            # below our target — independent of whether we are braking right
            # now. (A binary blocked-timer reset itself every time braking
            # opened the gap, so a slow-moving leader caused endless
            # brake/accelerate stop-go and never an overtake.)
            if lead_speed < 0.85 * self.v_target:
                self._block_s += 0.1
            if self._block_s > 2.5 and wp is not None:
                for side in (0, 1):
                    nbr = self._adjacent_driving(wp, side)
                    if self._middle_only and not is_middle_lane(
                            self._carla, nbr):
                        continue
                    if nbr is not None and self._lane_clear(nbr, me, fps):
                        self._ot_side = side
                        self._ot_ticks = 80  # ~8 s safety timeout
                        self._ot_from = (
                            wp.road_id, wp.section_id, wp.lane_id)
                        self._block_s = 0.0
                        break
            self.state = (f"following {lead.id} ({lead.type_id.split('.')[-1]}, "
                          f"{lead_speed:.1f} m/s) at {lead_gap:.1f} m"
                          f"{', in body strip' if not body_clear else ''}"
                          f"{', no creep: it has driven' if lead_ever_moved and not lead_is_ego else ''}")
            if lead_gap < 2.5:
                v.apply_control(self._carla.VehicleControl(
                    throttle=0.0, brake=0.8, steer=steer))
                return
            # ACC-style following: converge on the leader's speed, modulated
            # by the bumper gap error around a 6 m standing distance — smooth
            # trail instead of bang-bang braking.
            v_des = min(self.v_target,
                        max(0.0, lead_speed + 0.4 * (lead_gap - 6.0)))
            err = v_des - speed
            throttle = self._throttle(0.25, 0.3, err)
            brake = 0.0 if err > -0.4 else min(0.6, -0.35 * err)
            v.apply_control(self._carla.VehicleControl(
                throttle=throttle, brake=brake, steer=steer))
            return

        self.state = "free road"
        self._block_s = max(0.0, self._block_s - 0.2)  # free road → cool down
        err = self.v_target - speed
        throttle = self._throttle(0.25, 0.25, err)
        brake = 0.0 if err > -0.5 else min(0.5, -0.3 * err)

        v.apply_control(self._carla.VehicleControl(
            throttle=throttle, brake=brake, steer=steer))


def parse_vehicle_mix(expr, lib, tag):
    """'id:weight,id:weight,...' -> {blueprint_id: weight}.

    A weight may be omitted (defaults to 1). Ids this build does not carry are dropped with a
    warning so the mix still works on a stock CARLA; the survivors keep their
    relative weights because the plan normalises by their sum.
    """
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
            print(f"[{tag}] bad weight in '{part}', using 1.0", flush=True)
            weight = 1.0
        if weight <= 0.0:
            continue
        if not lib.filter(bp_id):
            print(f"[{tag}] blueprint not on this build, skipping: {bp_id}", flush=True)
            continue
        mix[bp_id] = mix.get(bp_id, 0.0) + weight
    return mix


def weighted_plan(mix, count, rng):
    """`count` blueprint ids drawn to the configured weights, shuffled.

    Deciding the whole plan UP FRONT is what makes the realized mix match the
    configured one. Drawing per spawn attempt and moving on when
    try_spawn_actor fails silently replaces the loser with whatever the next
    draw gives, and large blueprints lose far more often -- a narrow lane
    cannot take a ~2.9 m wide bus or truck -- so the realized mix drifts
    toward small vehicles. With a plan, a failure costs a
    spot, not a vehicle type.

    Largest-remainder apportionment, so a weight of 1 in 13 still appears at
    small counts instead of rounding away.
    """
    ids = sorted(mix)
    total = float(sum(mix[i] for i in ids))
    quota = [count * mix[i] / total for i in ids]
    base = [int(q) for q in quota]
    leftover = count - sum(base)
    if leftover > 0:
        order = sorted(range(len(ids)), key=lambda i: quota[i] - base[i], reverse=True)
        for k in range(leftover):
            base[order[k % len(order)]] += 1
    plan = []
    for bp_id, n in zip(ids, base):
        plan.extend([bp_id] * n)
    rng.shuffle(plan)
    return plan


def report_mix(tag, planned, spawned_ids, collisions, unplaced):
    print(f"[{tag}] blueprint mix (planned -> spawned):", flush=True)
    got = Counter(spawned_ids)
    for bp_id in sorted(planned, key=lambda k: (-planned[k], k)):
        note = ""
        if collisions.get(bp_id):
            note += f", {collisions[bp_id]} spawn collisions"
        if unplaced.get(bp_id):
            note += f", {unplaced[bp_id]} never placed"
        print(f"[{tag}]   {bp_id:<42} {planned[bp_id]:3d} -> {got.get(bp_id, 0):3d}{note}",
              flush=True)


def wait_for_ego(world, role_name, timeout_s=90.0):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        for actor in world.get_actors().filter("vehicle.*"):
            if actor.attributes.get("role_name") == role_name:
                return actor
        # A client that joins a synchronous world sees an empty actor list until
        # its first snapshot arrives; polling get_actors() alone does not fetch one.
        try:
            world.wait_for_tick(1.0)
        except RuntimeError:
            time.sleep(1.0)
    return None


def main():
    args = parse_args()
    carla = import_carla()

    world = None
    deadline = time.time() + 120.0
    while world is None:
        try:
            client = carla.Client(args.host, args.port)
            client.set_timeout(5.0)
            world = client.get_world()
        except RuntimeError:
            if time.time() > deadline:
                print("[traffic] FATAL: no CARLA after 120 s", flush=True)
                return 1
            print("[traffic] waiting for CARLA...", flush=True)
            time.sleep(3.0)
    client.set_timeout(10.0)

    if args.center is not None:
        # map frame -> CARLA: y flips (same convention as snu_taxi_offline_map).
        ego = None
        ego_loc = carla.Location(x=args.center[0], y=-args.center[1], z=0.0)
        print(f"[traffic] center map({args.center[0]:.1f}, "
              f"{args.center[1]:.1f}), no ego", flush=True)
    else:
        ego = wait_for_ego(world, args.role_name)
        if ego is None:
            print(f"[traffic] FATAL: ego '{args.role_name}' not found", flush=True)
            return 1
        ego_loc = ego.get_transform().location

    rng = random.Random(args.seed)
    cmap = world.get_map()

    # Candidate spots: driving-lane waypoints in an annulus around the ego,
    # spaced out and clear of existing vehicles.
    wps = [
        wp for wp in cmap.generate_waypoints(5.0)
        if args.min_ego_gap
        <= wp.transform.location.distance(ego_loc) <= args.radius
    ]
    rng.shuffle(wps)

    existing = [a.get_transform().location
                for a in world.get_actors().filter("vehicle.*")]
    lib = world.get_blueprint_library()
    mix = parse_vehicle_mix(args.vehicle_mix, lib, "traffic")
    if not mix:
        sys.exit("[traffic] no usable blueprint in --vehicle-mix")
    parked_mix = parse_vehicle_mix(args.parked_vehicle_mix, lib, "traffic/parked")
    if args.parked_vehicle_mix.strip() and not parked_mix:
        sys.exit("[traffic] no usable blueprint in --parked-vehicle-mix")
    n_moving = min(args.count, int(round(args.count * args.moving_fraction)))
    n_parked = args.count - n_moving
    if parked_mix:
        # Two plans, so each share keeps its own weights. Order matters: it
        # lines up with `roles` below.
        plan = (weighted_plan(mix, n_moving, rng)
                + weighted_plan(parked_mix, n_parked, rng))
    else:
        plan = weighted_plan(mix, args.count, rng)

    def near_junction(wp):
        # 교차로 안 또는 전후 근접(앞 15 m / 뒤 8 m). 교차로 입구에
        # 비스듬히 선 정지 차량이 팔로워의 회전 아크를 영구히 막는
        # 사고 유형(2026-07-28 soak 부검: 1845→1827)의 원천 차단용.
        if wp.is_junction:
            return True
        for d in (5.0, 10.0, 15.0):
            if any(w.is_junction for w in (wp.next(d) or [])):
                return True
        for d in (4.0, 8.0):
            if any(w.is_junction for w in (wp.previous(d) or [])):
                return True
        return False

    # Roles are fixed BEFORE spawning, so each draws from its own spots:
    # movers from middle lanes when --middle-lanes-only, stationary vehicles
    # away from junctions. Picking roles after the fact (as before) let an
    # outer-lane spawn become a mover, and a stationary shortfall silently
    # moved the quota over to the movers.
    pools = {
        "move": [w for w in wps
                 if not args.middle_lanes_only or is_middle_lane(carla, w)],
        "park": [w for w in wps if not near_junction(w)],
    }
    if args.middle_lanes_only:
        print(f"[traffic] middle lanes only: {len(pools['move'])}/{len(wps)} "
              "candidate spots for the movers", flush=True)
    roles = ["move"] * n_moving + ["park"] * (len(plan) - n_moving)

    # One planned blueprint per slot, retried across spots until it places.
    # A spot lost to min_gap is dropped for good (the gap only tightens as
    # vehicles land), but a spot that merely lost a spawn collision stays in
    # the pool -- a shorter blueprint may still fit there.
    spawned = []
    role_of = {}
    collisions = Counter()
    unplaced = Counter()
    for bp_id, role in zip(plan, roles):
        pool = pools[role]
        i = 0
        placed = False
        while i < len(pool):
            wp = pool[i]
            loc = wp.transform.location
            if any(loc.distance(e) < args.min_gap for e in existing):
                pool.pop(i)
                continue
            bp = lib.find(bp_id)
            bp.set_attribute("role_name", f"traffic_{len(spawned)}")
            tf = wp.transform
            tf.location.z += 0.3
            v = world.try_spawn_actor(bp, tf)
            if v is None:
                collisions[bp_id] += 1
                i += 1
                continue
            pool.pop(i)
            spawned.append(v)
            role_of[v.id] = role
            existing.append(loc)
            placed = True
            break
        if not placed:
            unplaced[bp_id] += 1
    report_mix("traffic", Counter(plan), [v.type_id for v in spawned],
               collisions, unplaced)

    n_fast = int(round(n_moving * args.fast_fraction))
    n_slow = int(round(n_moving * args.slow_fraction))
    base_ms = args.speed_kmh / 3.6
    fast_ms = base_ms * args.fast_factor
    slow_ms = base_ms * args.slow_factor

    _pool = {"wps": None}

    def fresh_spot(eloc, occupied):
        # 스턱 mover 재배치용 신선한 자리: 교차로-안전 waypoint 중 ego
        # annulus 안, 기존 차량과 min_gap 이상. 못 찾으면 None(despawn 폴백).
        if _pool["wps"] is None:
            _pool["wps"] = [w for w in cmap.generate_waypoints(5.0)
                            if not near_junction(w)
                            and (not args.middle_lanes_only
                                 or is_middle_lane(carla, w))]
        gap = (args.relocate_min_ego_gap
               if args.relocate_min_ego_gap is not None else args.min_ego_gap)
        cand = [w for w in _pool["wps"]
                if gap <= w.transform.location.distance(eloc) <= args.radius]
        rng.shuffle(cand)
        for w in cand:
            loc = w.transform.location
            if all(loc.distance(o) > args.min_gap for o in occupied):
                return w
        return None

    movers, parked = [], []
    for v in spawned:
        if role_of[v.id] == "park":
            v.apply_control(carla.VehicleControl(
                throttle=0.0, brake=1.0, hand_brake=True))
            parked.append(v)
        else:
            # Speed groups by mover index (spawn order is rng-shuffled, so the
            # groups are spatially random): fast → slow → base (ego-like).
            j = len(movers)
            if j < n_fast:
                speed = fast_ms
            elif j < n_fast + n_slow:
                speed = slow_ms
            else:
                speed = base_ms
            movers.append(LaneFollower(carla, cmap, v, speed,
                                       args.middle_lanes_only))

    n_base = max(0, len(movers) - n_fast - n_slow)
    print(
        f"[traffic] spawned {len(spawned)}/{args.count} vehicles: "
        f"{len(movers)} driving ({n_fast} fast @~{fast_ms*3.6:.0f}, "
        f"{n_base} ego-like @~{args.speed_kmh:.0f}, "
        f"{n_slow} slow @~{slow_ms*3.6:.0f} km/h), "
        f"{len(parked)} stationary. seed={args.seed}",
        flush=True)

    # Drive off the sim tick (works in sync mode without owning the tick).
    wreck_strikes = {}   # frozenset({id,id}) → consecutive-stuck count
    stuck_checks = {}    # mover id → consecutive stopped watchdog checks
    ego_contact = {}     # mover id → checks stopped against the stopped ego
    pinned_checks = {}   # mover id → checks stopped while seeing a free road
    moved_ids = set()    # 스폰 후 한 번이라도 주행한 차량 — 사고 판정의
                         # 필요조건 (가까이 배치된 정지 스폰 쌍을 사고로
                         # 오인해 삭제하는 false positive 방지, 2026-07-28)
    tick_n = 0
    try:
        while True:
            try:
                world.wait_for_tick(seconds=5.0)
            except RuntimeError:
                continue  # tick master paused — keep waiting
            vehicles = list(world.get_actors().filter("vehicle.*"))
            fps = footprints(vehicles, args.role_name)
            for m in movers:
                try:
                    m.step(fps, moved_ids)
                except RuntimeError:
                    pass  # actor gone (collision cleanup etc.)
            # ── Wreck watchdog (2026-07-28): traffic-vs-traffic crashes
            # left wrecked pairs blocking the road for the whole session
            # (field-observed). Every ~5 s, a pair of OUR vehicles whose
            # boxes touch (gap < 0.3 m) and both stopped for two consecutive
            # checks is despawned; a flipped vehicle goes immediately. The
            # ego is never touched -- a mover stuck against it is moved
            # instead (below).
            tick_n += 1
            if tick_n % 50 == 0:
                ours = [s for s in spawned if s.is_alive]
                for s in ours:
                    vv = s.get_velocity()
                    if math.hypot(vv.x, vv.y) > 0.5:
                        moved_ids.add(s.id)
                flipped = set()
                for s in ours:
                    r = s.get_transform().rotation
                    if abs(r.roll) > 45.0 or abs(r.pitch) > 45.0:
                        flipped.add(s.id)
                dead = set(flipped)
                mover_ids = set(m.vehicle.id for m in movers)
                try:
                    if ego is None:
                        eloc = ego_loc  # --center: relocate around it
                    else:
                        eloc = ego.get_location() if ego.is_alive else None
                except RuntimeError:
                    eloc = None

                def relocate(s):
                    # 신선한 자리로 텔레포트 + 팔로워 상태 리셋. 실패 시 False.
                    if eloc is None:
                        return False
                    occupied = []
                    for o in vehicles:
                        if o.id != s.id:
                            try:
                                occupied.append(o.get_location())
                            except RuntimeError:
                                pass
                    wp_new = fresh_spot(eloc, occupied)
                    if wp_new is None:
                        return False
                    tf2 = wp_new.transform
                    tf2.location.z += 0.3
                    try:
                        s.set_transform(tf2)
                        s.set_target_velocity(carla.Vector3D(0.0, 0.0, 0.0))
                    except RuntimeError:
                        return False
                    for mi, m in enumerate(movers):
                        if m.vehicle.id == s.id:
                            movers[mi] = LaneFollower(carla, cmap, s,
                                                      m.v_target,
                                                      args.middle_lanes_only)
                            break
                    return True
                import itertools as _it
                for a, b in _it.combinations(ours, 2):
                    if a.id in dead or b.id in dead:
                        continue
                    fa, fb = fps.get(a.id), fps.get(b.id)
                    if fa is None or fb is None:
                        continue
                    if (math.hypot(fa.x - fb.x, fa.y - fb.y)
                            > fa.hx + fb.hx + 1.0
                            or box_gap(fa, fb) > 0.3):
                        continue
                    va, vb = a.get_velocity(), b.get_velocity()
                    if a.id not in moved_ids and b.id not in moved_ids:
                        continue   # 둘 다 스폰 후 무이동 = 주차 배치, 사고 아님
                    if (math.hypot(va.x, va.y) < 0.1
                            and math.hypot(vb.x, vb.y) < 0.1):
                        k = frozenset((a.id, b.id))
                        wreck_strikes[k] = wreck_strikes.get(k, 0) + 1
                        if wreck_strikes[k] >= 2:
                            dead.update((a.id, b.id))
                # Stuck movers, every ~5 s. A vehicle teleported out of the
                # ego's sensing range is invisible to the stack, but one
                # vanishing inside it breaks tracking and frees the ego's
                # path unrealistically. So inside the view (within
                # relocate_min_ego_gap of the ego) a mover first tries to
                # free itself and is moved only as a last resort:
                # - box contact with the stopped ego, 2 checks (a crash the
                #   ego cannot back out of -- otherwise both can stand for
                #   minutes): back off 3 m, up
                #   to 2 tries, then relocate
                # - pinned: full throttle on a "free road" yet standing, 4
                #   checks (e.g. a vehicle that stopped to yield at a speed
                #   bump does not pull over it from rest: throttle 1.0, no
                #   brake, still). Reverse 8 m
                #   and take it with some speed, up to 2 tries, then
                #   relocate if out of view
                # - any other standstill (a queue, a yield, a 2-lane-wide
                #   parked vehicle): relocate after 90 s out of view, after
                #   300 s in view
                # (Earlier: everything within 25 m of the ego was exempt
                # forever, everything else went after 90 s.)
                ego_fp = next((f for f in fps.values() if f.is_ego), None)
                view = (args.relocate_min_ego_gap
                        if args.relocate_min_ego_gap is not None
                        else args.min_ego_gap)

                def where(s):
                    # position (map frame) + the follower's last decision,
                    # read before relocate() resets the follower
                    f = fps.get(s.id)
                    last = next((m.state for m in movers
                                 if m.vehicle.id == s.id), "?")
                    pos = (f"at map ({f.x:.1f}, {-f.y:.1f}), "
                           if f is not None else "")
                    return f"{pos}last: {last}"

                def move_away(s, why, tag):
                    info = where(s)
                    if relocate(s):
                        print(f"[traffic] {tag} {s.id} relocated ({why}) "
                              f"{info}", flush=True)
                    else:
                        print(f"[traffic] {tag} {s.id} despawned ({why}, "
                              f"no free spot) {info}", flush=True)
                        dead.add(s.id)
                    for d in (stuck_checks, ego_contact, pinned_checks):
                        d.pop(s.id, None)

                for s in ours:
                    if s.id not in mover_ids or s.id in dead:
                        continue
                    fs = fps.get(s.id)
                    m = next((m for m in movers if m.vehicle.id == s.id), None)
                    if fs is None or m is None or m.backing_off():
                        continue
                    if fs.speed >= 0.1:
                        for d in (stuck_checks, ego_contact, pinned_checks):
                            d.pop(s.id, None)
                        continue
                    if ego_fp is not None:
                        d_ego = box_gap(fs, ego_fp)
                    elif eloc is not None:  # --center: no ego, its point
                        d_ego = s.get_location().distance(eloc)
                    else:
                        d_ego = None
                    in_view = d_ego is not None and d_ego < view
                    stuck_checks[s.id] = stuck_checks.get(s.id, 0) + 1
                    if (ego_fp is not None and ego_fp.speed < 0.1
                            and d_ego < 0.3):
                        ego_contact[s.id] = ego_contact.get(s.id, 0) + 1
                        if ego_contact[s.id] >= 2:
                            ego_contact[s.id] = 0
                            if m.backoff_tries < 2:
                                print(f"[traffic] mover {s.id} backing off "
                                      f"the ego, {where(s)}", flush=True)
                                m.start_backoff(3.0)
                            else:
                                move_away(s, "in contact with the stopped "
                                          "ego, backing off failed", "mover")
                            continue
                    else:
                        ego_contact.pop(s.id, None)
                    if m.state == "free road":
                        pinned_checks[s.id] = pinned_checks.get(s.id, 0) + 1
                        if pinned_checks[s.id] >= 4:
                            pinned_checks[s.id] = 0
                            if m.backoff_tries < 2:
                                ctl = s.get_control()
                                rot = s.get_transform().rotation
                                print(f"[traffic] pinned mover {s.id} "
                                      f"backing off, {where(s)}; control "
                                      f"thr {ctl.throttle:.2f} brk {ctl.brake:.2f} "
                                      f"hand {ctl.hand_brake} rev {ctl.reverse} "
                                      f"gear {ctl.gear}, pitch {rot.pitch:.1f} "
                                      f"roll {rot.roll:.1f}", flush=True)
                                m.start_backoff(8.0)
                                continue
                            if not in_view:
                                move_away(s, "pinned on a free road, backing "
                                          "off failed", "pinned mover")
                                continue
                    else:
                        pinned_checks.pop(s.id, None)
                    if stuck_checks[s.id] >= (60 if in_view else 36):
                        move_away(s, "stopped >300 s in the ego's view"
                                  if in_view else "stopped >90 s",
                                  "stuck mover")
                if dead:
                    n_rel = n_del = 0
                    destroyed = set()
                    for s in list(ours):
                        if s.id not in dead:
                            continue
                        # 사고 쌍의 mover는 파괴 대신 재배치(밀도 보존);
                        # 전복차·재배치 실패·비-mover는 파괴.
                        if (s.id in mover_ids and s.id not in flipped
                                and relocate(s)):
                            n_rel += 1
                        else:
                            try:
                                s.destroy()
                            except RuntimeError:
                                pass
                            destroyed.add(s.id)
                            n_del += 1
                    print(f"[traffic] wreck cleanup: {n_rel} relocated, "
                          f"{n_del} removed", flush=True)
                    movers[:] = [m for m in movers
                                 if m.vehicle.id not in destroyed]
                    wreck_strikes = {k: c for k, c in wreck_strikes.items()
                                     if not (k & dead)}
                    for i in dead:
                        stuck_checks.pop(i, None)
                        ego_contact.pop(i, None)
                        pinned_checks.pop(i, None)
    except KeyboardInterrupt:
        pass
    finally:
        print("[traffic] cleaning up...", flush=True)
        for v in spawned:
            try:
                v.destroy()
            except RuntimeError:
                pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
