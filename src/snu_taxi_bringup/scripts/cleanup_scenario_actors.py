#!/usr/bin/env python3
"""Remove ego and parked actors left by an SNU Taxi CARLA scenario."""

import argparse
import signal
import time

import carla


def is_scenario_role(role_name, ego_role_name):
    return role_name == ego_role_name or role_name.startswith("parked_")


def is_stale_orphan_sensor(actor, sensor_role_names):
    return (
        actor.type_id.startswith("sensor.")
        and actor.parent is None
        and str(actor.attributes.get("role_name", "")) in sensor_role_names
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--ego-role-name", default="ego_vehicle")
    parser.add_argument("--sensor-role-names", default="gnss,imu")
    parser.add_argument("--settle-seconds", type=float, default=0.25)
    parser.add_argument("--wait-for-signal", action="store_true")
    args = parser.parse_args()

    if args.wait_for_signal:
        shutting_down = False

        def shutdown_handler(signum, frame):
            del signum, frame
            nonlocal shutting_down
            shutting_down = True

        signal.signal(signal.SIGINT, shutdown_handler)
        signal.signal(signal.SIGTERM, shutdown_handler)
        while not shutting_down:
            time.sleep(0.25)

    if args.settle_seconds > 0.0:
        time.sleep(args.settle_seconds)
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    # A fresh client sees no actors until its first snapshot; after a hard-killed
    # run the world is still synchronous with nobody ticking, so tick once.
    try:
        world.wait_for_tick(1.0)
    except RuntimeError:
        settings = world.get_settings()
        if settings.synchronous_mode:
            world.tick()
            # Synchronous with nobody ticking is what a killed run leaves behind;
            # reset it so the next bridge does not inherit it as "original".
            settings.synchronous_mode = False
            world.apply_settings(settings)
    actors = list(world.get_actors())
    sensor_role_names = {
        name.strip() for name in args.sensor_role_names.split(",") if name.strip()
    }
    root_ids = {
        actor.id
        for actor in actors
        if is_scenario_role(
            str(actor.attributes.get("role_name", "")), args.ego_role_name
        )
    }
    selected = []
    for actor in actors:
        if is_stale_orphan_sensor(actor, sensor_role_names):
            selected.append(actor)
            continue
        current = actor
        while current is not None:
            if current.id in root_ids:
                selected.append(actor)
                break
            current = getattr(current, "parent", None)

    selected.sort(key=lambda actor: actor.type_id.startswith("vehicle."))
    destroyed = []
    for actor in selected:
        try:
            if actor.destroy():
                destroyed.append(actor.id)
        except RuntimeError:
            pass
    print(
        f"[scenario-cleanup] destroyed={len(destroyed)} ids={destroyed}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
