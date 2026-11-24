#!/usr/bin/env python3
import argparse
import os
import signal
import glob
import sys
import time
from math import cos, radians, sin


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


def wait_for_ego(world, role_name, timeout_s, running_flag):
    deadline = time.time() + timeout_s
    while running_flag[0] and time.time() < deadline:
        for actor in world.get_actors().filter("vehicle.*"):
            if actor.attributes.get("role_name") == role_name:
                return actor
        # A client that joins a synchronous world sees an empty actor list until
        # its first snapshot arrives; polling get_actors() alone does not fetch one.
        try:
            world.wait_for_tick(1.0)
        except RuntimeError:
            time.sleep(0.1)
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--role-name", default="ego_vehicle")
    parser.add_argument("--distance", type=float, default=8.0)
    parser.add_argument("--height", type=float, default=5.0)
    parser.add_argument("--pitch", type=float, default=-20.0)
    parser.add_argument("--yaw-offset", type=float, default=0.0)
    parser.add_argument("--hz", type=float, default=12.0)
    args = parser.parse_args()

    carla = import_carla()
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    spectator = world.get_spectator()

    running = [True]

    def _stop(signum, frame):
        del signum, frame
        running[0] = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    ego = None
    period = 1.0 / max(args.hz, 1.0)

    while running[0]:
        if ego is None or not ego.is_alive:
            ego = wait_for_ego(world, args.role_name, 1.0, running)
            if ego is None:
                time.sleep(0.2)
                continue

        tf = ego.get_transform()
        yaw_deg = tf.rotation.yaw + args.yaw_offset
        yaw_rad = radians(yaw_deg)

        spectator_tf = carla.Transform(
            carla.Location(
                x=tf.location.x - args.distance * cos(yaw_rad),
                y=tf.location.y - args.distance * sin(yaw_rad),
                z=tf.location.z + args.height,
            ),
            carla.Rotation(
                pitch=args.pitch,
                yaw=yaw_deg,
                roll=0.0,
            ),
        )
        spectator.set_transform(spectator_tf)
        time.sleep(period)


if __name__ == "__main__":
    main()
