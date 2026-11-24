#!/usr/bin/env python3
"""viz_all_vehicles_gt.py — 맵 전체 모든 차량을 주황 3D 큐브로 (GT 시각화).

CARLA 액터를 직접 읽어 ego를 제외한 모든 차량(정지·주행 모두)을 같은
주황 CUBE로 10 Hz 발행한다. 인지 파이프라인과 무관한 순수 GT 디버그 레이어.

CARLA world -> map frame: x, -y, yaw -> -yaw (bridge와 동일 규약).

사용: ros2 스택과 함께 —
  python3 viz_all_vehicles_gt.py [--topic /viz/all_vehicles_gt] [--rate 10]
RViz: Add → MarkerArray → /viz/all_vehicles_gt
"""

import argparse
import glob
import math
import os
import sys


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--topic", default="/viz/all_vehicles_gt")
    ap.add_argument("--rate", type=float, default=10.0)
    args = ap.parse_args()

    carla = import_carla()
    # 기동 재시도: launch가 이 노드를 12초 시점에 띄우는데 bev 모드는 맵
    # 리로드/모델 로드로 시뮬레이터가 한동안 응답 불가 — 한 번의 타임아웃으로
    # 죽지 않고 최대 3분 대기한다 (field-observed 2026-07-28).
    import time as _t0
    world = None
    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    deadline = _t0.time() + 180.0
    while world is None:
        try:
            world = client.get_world()
        except RuntimeError:
            if _t0.time() > deadline:
                raise
            print("[viz-veh-gt] waiting for simulator...", flush=True)
            _t0.sleep(3.0)

    import rclpy
    from rclpy.node import Node
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = Node("viz_all_vehicles_gt")
    pub = node.create_publisher(MarkerArray, args.topic, 1)

    # 액터 목록/제원은 2초 캐시 (extent는 불변) — 틱마다 액터별 RPC를 치면
    # 시뮬레이터 히컵 한 번에 RuntimeError로 노드가 통째로 죽는다
    # (field-observed 2026-07-28). 틱 본문도 예외 내성.
    cache = {"t": 0.0, "veh": []}   # veh: (id, hx, hy, hz, bz)
    import time as _time

    def refresh_cache():
        veh = []
        for a in world.get_actors().filter("vehicle.*"):
            try:
                if a.attributes.get("role_name") == "ego_vehicle":
                    continue
                bb = a.bounding_box
                veh.append((a.id, bb.extent.x, bb.extent.y, bb.extent.z,
                            bb.location.z))
            except RuntimeError:
                continue
        cache["veh"] = veh
        cache["t"] = _time.time()

    def tick():
        try:
            if _time.time() - cache["t"] > 2.0:
                refresh_cache()
            snap = world.get_snapshot()
        except RuntimeError:
            return   # 시뮬레이터 히컵 — 다음 틱에 재시도
        out = MarkerArray()
        wipe = Marker()
        wipe.header.frame_id = "map"
        wipe.ns = "veh_gt"
        wipe.action = Marker.DELETEALL
        out.markers.append(wipe)
        stamp = node.get_clock().now().to_msg()
        for vid, hx, hy, hz, bz in cache["veh"]:
            asnap = snap.find(vid)
            if asnap is None:
                continue
            tf = asnap.get_transform()
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = stamp
            m.ns = "veh_gt"
            m.id = vid
            m.type = Marker.CUBE
            m.action = Marker.ADD
            # CARLA -> map: x, -y, yaw -> -yaw
            yaw = -math.radians(tf.rotation.yaw)
            m.pose.position.x = tf.location.x
            m.pose.position.y = -tf.location.y
            m.pose.position.z = tf.location.z + bz + hz
            m.pose.orientation.z = math.sin(0.5 * yaw)
            m.pose.orientation.w = math.cos(0.5 * yaw)
            m.scale.x = 2.0 * hx
            m.scale.y = 2.0 * hy
            m.scale.z = 2.0 * hz
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.45, 0.0, 0.75
            out.markers.append(m)
        pub.publish(out)

    node.create_timer(1.0 / max(args.rate, 0.5), tick)
    print(f"[viz-veh-gt] publishing on {args.topic} @ {args.rate} Hz",
          flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
