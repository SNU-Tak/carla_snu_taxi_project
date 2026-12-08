"""
snu_taxi_ad_carla.launch.py — SNU Taxi AD runtime + CARLA ROS Bridge 통합 런치

사용법:
  ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py
  ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py \
      carla_host:=localhost carla_port:=2000 goal_x:=106.15 goal_y:=137.81
  # 플래너 -> (가속도, 곡률) -> snu_taxi_actuation -> 하위 제어기 -> CARLA 어댑터.
  # 기본 planner:=sampling (snu_taxi_sampling_planner), planner:=rl 로 플래너만 교체
  ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py planner:=rl

CARLA 서버를 먼저 실행해야 합니다:
  $CARLA_ROOT/CarlaUE4.sh -RenderOffScreen
"""

import json
import copy
import math
import os
import glob
import sys
import tempfile
import importlib.util
import shutil
import zipfile
import socket
from pathlib import Path
import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    LogInfo,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)


def _host_addresses(host):
    try:
        return {entry[4][0] for entry in socket.getaddrinfo(host, None)}
    except OSError:
        return {host}


def _existing_bridge_pids(host, port, proc_root="/proc"):
    """A second synchronous bridge can destroy the first stack's ego actors.

    Inspect processes rather than DDS discovery: a bridge in another ROS
    domain still controls the same CARLA world. Only match its server endpoint.
    """
    pids = []
    addresses = _host_addresses(host)
    for process in Path(proc_root).glob("[0-9]*"):
        try:
            argv = (process / "cmdline").read_bytes().decode().split("\0")
            if not any(arg.endswith("/carla_ros_bridge/bridge") for arg in argv):
                continue
            params = {}
            for index, arg in enumerate(argv[:-1]):
                if arg == "--params-file":
                    with open(argv[index + 1], encoding="utf-8") as handle:
                        data = yaml.safe_load(handle) or {}
                    for value in data.values():
                        if isinstance(value, dict):
                            params.update(value.get("ros__parameters", {}))
                elif arg in ("-p", "--param"):
                    key, sep, value = argv[index + 1].partition(":=")
                    if sep:
                        params[key] = value
            if int(params.get("port", 2000)) == port and addresses.intersection(
                    _host_addresses(str(params.get("host", "localhost")))):
                pids.append(int(process.name))
        except (OSError, ValueError, yaml.YAMLError):
            # A process may exit while /proc is being read.
            continue
    return sorted(pids)


def _preflight_bridge(context):
    host = LaunchConfiguration("carla_host").perform(context)
    port = int(LaunchConfiguration("carla_port").perform(context))
    pids = _existing_bridge_pids(host, port)
    if pids:
        raise RuntimeError(
            f"CARLA bridge already running for {host}:{port}: PIDs {pids}. "
            "Stop the previous ROS launch (including orphan bridge processes) "
            "before starting another stack. No CARLA actors were changed.")
    return []


def _find_active_carla_api():
    spec = importlib.util.find_spec("carla")
    if spec is None or not spec.origin:
        return None

    package_dir = os.path.dirname(os.path.abspath(spec.origin))
    parent_dir = os.path.dirname(package_dir)
    if os.path.isdir(os.path.join(parent_dir, "carla")):
        return parent_dir
    return None


def _isolated_carla_api_root(api_root):
    if not api_root:
        return None

    carla_dir = os.path.join(api_root, "carla")
    if not os.path.isdir(carla_dir):
        return None

    isolated_root = os.path.join(tempfile.gettempdir(), "carla_pythonapi_isolated")
    os.makedirs(isolated_root, exist_ok=True)

    link_entries = ["carla", "carla.libs"]
    for name in link_entries:
        source = os.path.join(api_root, name)
        target = os.path.join(isolated_root, name)
        if not os.path.exists(source):
            continue

        if os.path.islink(target):
            if os.path.realpath(target) == os.path.realpath(source):
                continue
            os.unlink(target)
        elif os.path.isdir(target):
            shutil.rmtree(target)
        elif os.path.exists(target):
            os.remove(target)

        os.symlink(source, target)

    return isolated_root


def _isolated_carla_wheel_root(wheel_path):
    if not wheel_path or not os.path.isfile(wheel_path):
        return None

    stamp = (
        f"{os.path.realpath(wheel_path)}:"
        f"{os.path.getsize(wheel_path)}:"
        f"{int(os.path.getmtime(wheel_path))}"
    )
    wheel_tag = os.path.basename(wheel_path).replace(".", "_")
    extracted_root = os.path.join(tempfile.gettempdir(), f"carla_wheel_{wheel_tag}")
    stamp_path = os.path.join(extracted_root, ".wheel_stamp")
    package_dir = os.path.join(extracted_root, "carla")

    if os.path.isdir(package_dir) and os.path.isfile(stamp_path):
        try:
            with open(stamp_path, "r", encoding="utf-8") as handle:
                if handle.read().strip() == stamp:
                    return extracted_root
        except OSError:
            pass

    shutil.rmtree(extracted_root, ignore_errors=True)
    os.makedirs(extracted_root, exist_ok=True)
    with zipfile.ZipFile(wheel_path) as archive:
        archive.extractall(extracted_root)
    with open(stamp_path, "w", encoding="utf-8") as handle:
        handle.write(stamp)

    return extracted_root


def _matching_carla_wheels(dist_dir):
    version_tag = f"cp{sys.version_info.major}{sys.version_info.minor}"
    return sorted(glob.glob(os.path.join(dist_dir, f"carla-*-{version_tag}-*.whl")))


def _carla_pythonpath():
    paths = []

    explicit_api = os.environ.get("CARLA_PYTHONAPI_ROOT")
    if explicit_api and os.path.isdir(os.path.join(explicit_api, "carla")):
        paths.append(explicit_api)

    active_api = _isolated_carla_api_root(_find_active_carla_api())
    if active_api:
        paths.append(active_api)

    carla_root = os.environ.get("CARLA_ROOT")
    if carla_root:
        python_api = os.path.join(carla_root, "PythonAPI", "carla")
        dist_dir = os.path.join(python_api, "dist")
        matching_wheels = _matching_carla_wheels(dist_dir)
        if matching_wheels:
            extracted = _isolated_carla_wheel_root(matching_wheels[0])
            if extracted:
                paths.append(extracted)
        if os.path.isdir(python_api):
            paths.append(os.path.join(python_api, "agents"))
            paths.append(python_api)

    existing = os.environ.get("PYTHONPATH")
    if existing:
        paths.append(existing)

    deduped = []
    seen = set()
    for path in paths:
        if path and path not in seen:
            deduped.append(path)
            seen.add(path)
    return ":".join(deduped)


def _town_matches(current_name, requested_name):
    current = (current_name or "").split("/")[-1]
    requested = (requested_name or "").split("/")[-1]
    return current == requested


# <module>_log_level:=debug|info|warn|error sets the loggers of one module
# (a node's logger is its node name). Empty = follow log_level. Levels go on named loggers only: a
# bare --log-level debug would also open the rcl / rmw internals.
MODULE_LOGGERS = {
    "localization": ["localization"],
    "perception": ["object_detection_node"],
    "planning": [
        "route_planner", "rviz_goal_adapter", "point_goal_adapter",
        "drive_waypoints", "rl_planner", "sampling_planner",
    ],
    # control chain (actuation, lower controller, the CARLA adapter)
    "control": ["actuation", "lower_controller", "carla_control_adapter"],
}


# Per-town map folder under the snu_taxi_offline_map package's assets/
# (src/snu_taxi_offline_route/snu_taxi_offline_map/assets/<map>, installed to
# share/snu_taxi_offline_map/assets). The route planner reads its lanes layer; bump the
# folder when the map is re-imported. Keys are the level name CARLA reports (map.name's last path component; see
# _town_matches), so a matching town never triggers load_world — required for
# editor PIE worlds such as snu_eng_upper.
_TOWN_MAP_DIRS = {
    "snu_eng_upper": "snu_upper_eng_v1",
}


def _workspace_root():
    # <ws>/install/snu_taxi_bringup -> <ws> (planner:=rl looks for the
    # policy checkout under <ws>/src/SNU_Tak by default).
    prefix = Path(get_package_prefix("snu_taxi_bringup")).resolve()
    if prefix.parent.name == "install":
        return prefix.parent.parent
    return prefix.parent


def _offline_maps_root():
    return Path(get_package_share_directory("snu_taxi_offline_map")) / "assets"


def _map_dir(context):
    """The town's map folder (absolute), or "" for a town without one.

    map_dir:= names a folder under snu_taxi_offline_map/assets/ or a path; empty = the
    town's folder in _TOWN_MAP_DIRS.
    """
    value = LaunchConfiguration("map_dir").perform(context).strip()
    town = LaunchConfiguration("town").perform(context)
    if not value:
        value = _TOWN_MAP_DIRS.get(town, "")
    if not value:
        return ""
    folder = Path(value).expanduser()
    if not folder.is_absolute():
        folder = _offline_maps_root() / folder
    if not folder.is_dir():
        raise RuntimeError(
            f"offline map folder for town {town} not found: {folder}. Put it "
            "under src/snu_taxi_offline_route/snu_taxi_offline_map/assets/ and "
            "rebuild snu_taxi_offline_map, or pass map_dir:=<folder>")
    return str(folder)


def _load_bringup_defaults(config_path):
    try:
        with open(config_path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle) or {}
        if isinstance(data, dict):
            return data
    except Exception:
        pass
    return {}


def _scene_text(value):
    # Same rendering as the scene-arg defaults below (bools lowercase).
    return str(value).lower() if isinstance(value, bool) else str(value)


def _scene_arg(context, defaults, key):
    """A traffic launch arg, with carla_scene_params.yaml's per-town override.

    traffic_town_overrides.<town>.<key> replaces the file's base value when
    the arg was left at that base value; an explicit CLI value still wins.
    """
    value = LaunchConfiguration(key).perform(context)
    town = LaunchConfiguration("town").perform(context)
    override = (defaults.get("traffic_town_overrides") or {}).get(town) or {}
    if key in override and value == _scene_text(defaults.get(key)):
        return _scene_text(override[key])
    return value


def _vehicle_mix_arg(defaults, key, fallback):
    """carla_scene_params.yaml's {blueprint: weight} -> "id:weight,..." for the
    spawner CLIs (the --vehicle-mix syntax of spawn_traffic.py and the parked
    vehicle spawners)."""
    mix = defaults.get(key)
    if not isinstance(mix, dict) or not mix:
        return fallback
    parts = []
    for bp_id, weight in mix.items():
        try:
            w = float(weight)
        except (TypeError, ValueError):
            continue
        if w > 0.0:
            parts.append("%s:%g" % (str(bp_id).strip(), w))
    return ",".join(parts) if parts else fallback


def _load_yaml_mapping(path, label):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle) or {}
    except OSError as exc:
        raise RuntimeError(f"failed to load {label} {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise RuntimeError(f"{label} must contain a YAML mapping: {path}")
    return data


def _camera_spawn_keep(context, sensor_profile):
    """Predicate over camera sensor ids: spawned or not.

    `spawn_rgb_camera: false` still drops every camera. On top of that,
    `spawn_camera_ids` is an optional whitelist — empty means "all cameras in
    the sensor profile", which is the historical behaviour. The whitelist
    exists so a run can keep only the cameras it consumes (e.g. recording
    keeps front for the manual-control window and chase for the report video)
    without a separate sensor profile: the 6 surround cameras are 1920x1080
    at 10 Hz, and rendering/publishing the unused ones costs sim budget that
    the lidars need.
    """
    enabled = _parse_bool_value(
        "spawn_rgb_camera",
        LaunchConfiguration("spawn_rgb_camera").perform(context),
    )
    raw = LaunchConfiguration("spawn_camera_ids").perform(context)
    allowed = {token.strip() for token in raw.split(",") if token.strip()}
    if allowed:
        known = {
            str(sensor.get("id", ""))
            for sensor in sensor_profile.get("sensors", [])
            if str(sensor.get("type", "")).startswith("sensor.camera")
        }
        unknown = sorted(allowed - known)
        if unknown:
            raise RuntimeError(
                f"spawn_camera_ids lists cameras that the sensor profile does "
                f"not define: {unknown} (has: {sorted(known)})"
            )

    # The chase camera is viz-only (RViz panel / report video) and renders at
    # 1280x720, so a headless or GPU-tight run can drop it without touching
    # the sensor profile. Applied after the whitelist: naming it in
    # spawn_camera_ids and then disabling it here still drops it.
    chase = _parse_bool_value(
        "spawn_chase_camera",
        LaunchConfiguration("spawn_chase_camera").perform(context),
    )

    def keep(sensor_id):
        if not enabled:
            return False
        if not chase and "chase" in str(sensor_id):
            return False
        return not allowed or str(sensor_id) in allowed

    return keep


def _apply_camera_overrides(
    sensors, image_size_x="", image_size_y="", sensor_tick=""
):
    """Apply optional launch-time camera load overrides to a sensor profile."""
    overrides = {}
    for key, value, caster in (
        ("image_size_x", image_size_x, int),
        ("image_size_y", image_size_y, int),
        ("sensor_tick", sensor_tick, float),
    ):
        rendered = str(value).strip()
        if not rendered:
            continue
        parsed = caster(rendered)
        if parsed <= 0:
            raise RuntimeError(f"camera {key} override must be positive, got {value!r}")
        overrides[key] = parsed

    for sensor in sensors:
        if not str(sensor.get("type", "")).startswith("sensor.camera"):
            continue
        # "ignore_camera_overrides" is profile metadata (viz-only cameras such
        # as chase_camera keep native res/tick) — always strip it so it never
        # reaches the objects JSON as a bogus blueprint attribute.
        if sensor.pop("ignore_camera_overrides", False):
            continue
        if overrides:
            sensor.update(overrides)


# The rig mounted on the vehicle_filter default (vehicle.snu.zoox): cameras and
# LiDARs, spawned only with spawn_rgb_camera / spawn_lidar.
_SENSOR_PROFILE = "zoox_ot128_2_qt128_2_realtime.yaml"


def _load_sensor_profile():
    path = os.path.join(
        get_package_share_directory("snu_taxi_bringup"),
        "config", "sensor_profiles", _SENSOR_PROFILE)
    profile = _load_yaml_mapping(path, "sensor profile")
    profile_name = str(profile.get("name", "")).strip()
    sensors = profile.get("sensors")
    if not profile_name or not isinstance(sensors, list):
        raise RuntimeError(f"sensor profile must contain name and sensors: {path}")
    sensor_ids = [str(sensor.get("id", "")) for sensor in sensors]
    if any(not sensor_id for sensor_id in sensor_ids) or len(sensor_ids) != len(set(sensor_ids)):
        raise RuntimeError(f"sensor profile contains empty or duplicate sensor IDs: {path}")
    return path, profile


def _optional_launch_value(context, name):
    value = LaunchConfiguration(name).perform(context).strip()
    return value if value else None


def _parse_bool_value(name, value):
    lowered = value.lower()
    if lowered in ("true", "1", "yes", "on"):
        return True
    if lowered in ("false", "0", "no", "off"):
        return False
    raise RuntimeError(f"{name} must be a boolean string, got {value!r}")


def _optional_float_override(context, arg_name):
    value = _optional_launch_value(context, arg_name)
    if value is None:
        return None
    try:
        return float(value)
    except ValueError as exc:
        raise RuntimeError(f"{arg_name} must be a float, got {value!r}") from exc


# ── control chain ────────────────────────────────────────────────────────────
# Every planner publishes the same (accel, curvature) PlannerCommand on
# /planning/<ego>/command; snu_taxi_actuation turns it into /control/<ego>/command
# (counter-phase 4WS wheel angles + speed/accel) for the lower controller, and
# carla_control_adapter is the ONLY writer of /carla/<ego>/vehicle_control_cmd.
# Message contract: snu_taxi_control_msgs/msg/*.msg.
_ACTUATION_NODE = ("snu_taxi_actuation", "actuation_node")
# |accel| clamp of the chain: the vehicle's range, the same for every planner.
_SHARED_A_MAX = 8.0
# launch choice -> (package, executable); None = not started by this launch
# (a separately started node takes that slot).
_LOWER_CONTROLLERS = {
    "legacy": ("snu_taxi_lower_controller", "lower_legacy"),
    "none": None,
}
_CONTROL_ADAPTER = ("snu_taxi_lower_controller", "carla_control_adapter")
# Section of snu_taxi_ad_params.yaml with the vehicle values the chain and the
# planners share (no node of that name exists; the section is read by this launch).
_VEHICLE_SECTION = "snu_taxi_vehicle"

# Low-level pedal map (accel command -> throttle / brake) of the driven vehicle:
# a table file given with pedal_map:=<path> (relative paths are under this
# package's config/; default pedal_map_zoox.yaml). The keys are the control_*
# parameters the lower controller reads.
_DEFAULT_PEDAL_MAP = "pedal_map_zoox.yaml"
_PEDAL_MAP_TABLE_KEYS = (
    "control_pedal_map_speeds", "control_pedal_map_throttle",
    "control_pedal_map_throttle_accel", "control_pedal_map_brake",
    "control_pedal_map_brake_accel")
_PEDAL_MAP_SCALAR_KEYS = (
    "control_accel_deadband", "control_brake_deadband", "control_stop_hold_brake",
    "control_throttle_max", "control_brake_max")
# Shared chain values each C++ chain node declares (besides use_sim_time and
# ego_role_name); _chain_node_parameters passes only these, so no key is
# silently ignored. The actuation node gets its own dict (_shared_node_parameters).
_CHAIN_NODE_KEYS = {
    "carla_control_adapter": ("delta_f_max_deg", "delta_r_max_deg", "v_max"),
    "lower_controller": ("a_max",) + _PEDAL_MAP_SCALAR_KEYS + _PEDAL_MAP_TABLE_KEYS,
}


def _pedal_map_parameters(config_dir, table_path):
    """control_* parameters from the pedal map table file, checked and typed.

    table_path: absolute, or relative to config_dir (this package's config/).
    """
    given = os.path.expanduser(table_path or _DEFAULT_PEDAL_MAP)
    path = given if os.path.isabs(given) else os.path.join(config_dir, given)
    if not os.path.isfile(path):
        raise RuntimeError(f"pedal_map:={table_path}: no such table file ({path})")
    with open(path, encoding="utf-8") as handle:
        data = (yaml.safe_load(handle) or {}).get("pedal_map")
    if not isinstance(data, dict):
        raise RuntimeError(f"{path}: needs a top-level 'pedal_map:' mapping")
    missing = [k for k in _PEDAL_MAP_TABLE_KEYS + _PEDAL_MAP_SCALAR_KEYS
               if k not in data]
    if missing:
        raise RuntimeError(f"{path}: missing {', '.join(missing)}")
    out = {}
    for key in _PEDAL_MAP_SCALAR_KEYS:
        out[key] = float(data[key])
    for key in _PEDAL_MAP_TABLE_KEYS:
        out[key] = [float(x) for x in data[key]]
    speeds = out["control_pedal_map_speeds"]
    for grid, table in (("control_pedal_map_throttle", "control_pedal_map_throttle_accel"),
                        ("control_pedal_map_brake", "control_pedal_map_brake_accel")):
        if len(out[table]) != len(speeds) * len(out[grid]):
            raise RuntimeError(
                f"{path}: {table} has {len(out[table])} values, expected "
                f"{len(speeds)} speeds x {len(out[grid])} pedal values")
        if any(b <= a for a, b in zip(out[grid], out[grid][1:])):
            raise RuntimeError(f"{path}: {grid} must increase")
    if any(b <= a for a, b in zip(speeds, speeds[1:])):
        raise RuntimeError(f"{path}: control_pedal_map_speeds must increase")
    return out


def _actuation_speed_pi(context):
    """(kp, ki) of the actuation speed PI from actuation_speed_kp / actuation_speed_ki."""
    gains = []
    for name in ("actuation_speed_kp", "actuation_speed_ki"):
        text = LaunchConfiguration(name).perform(context).strip() or "0.0"
        try:
            value = float(text)
        except ValueError as exc:
            raise RuntimeError(f"{name}:={text} is not a number") from exc
        if value < 0.0:
            raise RuntimeError(f"{name}:={text} must be >= 0")
        gains.append(value)
    return tuple(gains)


def _cruise_speed_overrides(v_nom, v_max, vehicle_defaults):
    """vehicle_v_nom / vehicle_v_max from the v_nom:= and v_max:= launch args.

    None = argument not given. v_nom alone keeps the yaml v_max/v_nom ratio; v_max
    sets the cap itself, e.g. cruise 20 km/h under a 30 km/h limit.
    """
    overrides = {}
    yaml_v_nom = float(vehicle_defaults["vehicle_v_nom"])
    if v_nom is not None:
        overrides["vehicle_v_nom"] = v_nom
        overrides["vehicle_v_max"] = (
            v_nom * float(vehicle_defaults["vehicle_v_max"]) / yaml_v_nom)
    if v_max is not None:
        cruise = overrides.get("vehicle_v_nom", yaml_v_nom)
        if v_max < cruise:
            raise RuntimeError(
                f"v_max ({v_max:g}) must not be below the cruise speed v_nom ({cruise:g})")
        overrides["vehicle_v_max"] = v_max
    return overrides


def _launch_choice(context, name, allowed):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value not in allowed:
        raise RuntimeError(
            f"{name} must be one of {' | '.join(allowed)}, got {value!r}")
    return value


# Local planner selection. sampling = the rule-based baseline
# (snu_taxi_sampling_planner); rl = the learned PlanT-Flow policy
# (snu_taxi_rl_planner running a src/SNU_Tak checkpoint).
# Both publish (accel, curvature) on /planning/<ego>/command.
_PLANNERS = ("sampling", "rl")
_RL_DEFAULT_CHECKPOINT = "checkpoints/sim_v13h/sim_v13h_rl_00300.pt"   # under plant2_root (final policy, git LFS)


def _resolve_planner(context):
    if "planner" not in context.launch_configurations:
        return "sampling"      # contexts built without the argument (tests, older callers)
    return _launch_choice(context, "planner", _PLANNERS)


def _rl_settings(context):
    """Resolved planner:=rl paths and numbers (empty launch values -> defaults)."""
    root = LaunchConfiguration("plant2_root").perform(context).strip()
    root = Path(root).expanduser() if root else _workspace_root() / "src" / "SNU_Tak"
    ckpt = LaunchConfiguration("rl_checkpoint").perform(context).strip()
    ckpt = Path(ckpt).expanduser() if ckpt else root / _RL_DEFAULT_CHECKPOINT
    if not ckpt.is_absolute():
        ckpt = root / ckpt
    python = LaunchConfiguration("rl_python").perform(context).strip()
    python = Path(python).expanduser() if python else Path.home() / "venvs" / "plant2" / "bin" / "python"
    speed_limit_kmh = float(LaunchConfiguration("rl_speed_limit_kmh").perform(context))
    if not speed_limit_kmh > 0.0:
        raise RuntimeError(f"rl_speed_limit_kmh must be > 0, got {speed_limit_kmh}")
    return {"plant2_root": root, "checkpoint": ckpt, "python": python,
            "speed_limit_kmh": speed_limit_kmh,
            "device": LaunchConfiguration("rl_device").perform(context).strip() or "cuda",
            "safety_projection": _parse_bool_value(
                "rl_safety_projection",
                LaunchConfiguration("rl_safety_projection").perform(context))}


def _preflight_planner(context):
    """Fail before anything touches CARLA when the planner is unknown or not runnable."""
    if _resolve_planner(context) == "sampling":
        try:
            get_package_prefix("snu_taxi_sampling_planner")
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "planner:=sampling needs the snu_taxi_sampling_planner package (colcon build "
                "--packages-select snu_taxi_sampling_planner). No CARLA actors were changed.") from exc
    if _resolve_planner(context) == "rl":
        rl = _rl_settings(context)
        for what, path in (("plant2_root (SNU_Tak checkout)", rl["plant2_root"] / "drivesim" / "plantsim.py"),
                           ("rl_checkpoint", rl["checkpoint"]),
                           ("rl_python (venv with torch)", rl["python"])):
            if not path.is_file():
                raise RuntimeError(
                    f"planner:=rl: {what} not found: {path}. No CARLA actors were changed.")
        try:
            get_package_prefix("snu_taxi_rl_planner")
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "planner:=rl needs the snu_taxi_rl_planner package (colcon build "
                "--packages-select snu_taxi_rl_planner). No CARLA actors were changed.") from exc
    return []


def _resolve_control_options(context):
    """Validated control-chain launch arguments."""
    return {"lower_controller": _launch_choice(
        context, "lower_controller", tuple(_LOWER_CONTROLLERS))}


def _requested_chain_nodes(options):
    """Control-chain nodes this launch starts, in start order.

    The adapter comes first: it brake-holds until the first actuator command.
    lower_controller:=none leaves that slot to a node started by hand.
    """
    nodes = [
        {"name": "carla_control_adapter", "package": _CONTROL_ADAPTER[0],
         "executable": _CONTROL_ADAPTER[1], "requested_by": "the control chain",
         "alternative": ""},
        {"name": "actuation", "package": _ACTUATION_NODE[0],
         "executable": _ACTUATION_NODE[1], "requested_by": "the control chain",
         "alternative": ""},
    ]
    spec = _LOWER_CONTROLLERS[options["lower_controller"]]
    if spec is not None:
        nodes.append({
            "name": "lower_controller", "package": spec[0], "executable": spec[1],
            "requested_by": f"lower_controller:={options['lower_controller']}",
            "alternative": ", or pass lower_controller:=none and run your own node"})
    return nodes


def _check_node_executable(package, executable, requested_by, alternative=""):
    """Fail before CARLA is touched when a requested node is not installed."""
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError as exc:
        raise RuntimeError(
            f"{requested_by} needs the {package} package, which is not in "
            "this install. Build it (colcon build --symlink-install "
            f"--packages-select {package}) and source install/setup.zsh"
            f"{alternative}. No CARLA actors were changed.") from exc
    path = os.path.join(prefix, "lib", package, executable)
    if not os.path.isfile(path) or not os.access(path, os.X_OK):
        raise RuntimeError(
            f"Missing executable: {path} (needed by {requested_by}). Rebuild "
            f"{package} and source install/setup.zsh before launching"
            f"{alternative}. No CARLA actors were changed.")


def _control_params_file():
    """Lower controller / adapter parameters (config/control_chain_params.yaml)."""
    path = os.path.join(
        get_package_share_directory("snu_taxi_bringup"),
        "config", "control_chain_params.yaml")
    if not os.path.isfile(path):
        raise RuntimeError(
            f"the control chain needs {path}, which is not installed. "
            "Rebuild snu_taxi_bringup (colcon build --symlink-install "
            "--packages-select snu_taxi_bringup) and source "
            "install/setup.zsh. No CARLA actors were changed.")
    return path


def _preflight_control_chain(context):
    """Validate the control chain before anything touches CARLA.

    Runs right after the bridge preflight: a typo or a controller package that
    was never built must not cost a stale-actor cleanup and a bridge start
    before the launch dies.
    """
    options = _resolve_control_options(context)
    _control_params_file()
    for node in _requested_chain_nodes(options):
        _check_node_executable(
            node["package"], node["executable"],
            node["requested_by"], node["alternative"])
    return []


def _chain_common_parameters(vehicle, ego_role_name):
    """Vehicle / actuation values the chain nodes share.

    vehicle: the snu_taxi_vehicle section with the pedal map and this launch's
    cruise overrides applied. Each node gets its part (_chain_node_parameters,
    _shared_node_parameters) after control_chain_params.yaml, so these keys
    always win over that file. All numbers are floats: a node declaring a
    double rejects an integer override.
    """
    def value(key, fallback):
        return float(vehicle.get(key, fallback))

    def clamp01(x):
        return min(max(x, 0.0), 1.0)

    params = {
        "use_sim_time": True,
        "ego_role_name": ego_role_name,
        "wheelbase": max(0.5, value("vehicle_wheelbase", 2.5)),
        "delta_f_max_deg": min(max(value("vehicle_delta_f_max_deg", 30.0), 1.0), 89.0),
        "delta_r_max_deg": max(0.0, value("vehicle_delta_r_max_deg", 0.0)),
        "a_max": _SHARED_A_MAX,
        # follows the cruise (v_nom:= / v_max:=)
        "v_max": value("vehicle_v_max", 5.0),
        # pedal map scalars of the lower controller
        "control_accel_deadband": max(0.0, value("control_accel_deadband", 0.01)),
        "control_throttle_max": clamp01(value("control_throttle_max", 1.0)),
        "control_brake_max": clamp01(value("control_brake_max", 1.0)),
        "control_brake_deadband": max(0.0, value("control_brake_deadband", 0.0)),
        "control_stop_hold_brake": clamp01(value("control_stop_hold_brake", 0.0)),
    }
    # measured pedal map table (an empty list has no ROS parameter type)
    table = {key: vehicle.get(key) for key in _PEDAL_MAP_TABLE_KEYS}
    if all(isinstance(v, (list, tuple)) and v for v in table.values()):
        for key, v in table.items():
            params[key] = [float(x) for x in v]
    return params


def _chain_node_parameters(name, common_parameters):
    """The part of the shared chain values node `name` declares
    (carla_control_adapter | lower_controller)."""
    keys = ("use_sim_time", "ego_role_name") + _CHAIN_NODE_KEYS[name]
    return {key: common_parameters[key] for key in keys if key in common_parameters}


def _shared_node_parameters(name, common_parameters, speed_pi=(0.0, 0.0)):
    """Parameters of the snu_taxi_actuation node, from the chain's shared vehicle values.

    speed_pi: the actuation speed PI gains (actuation_speed_kp / _ki), off by default:
    speed feedback lives in the planners and a second speed loop here over-braked.
    """
    return {
        "use_sim_time": True,
        "ego_role_name": common_parameters["ego_role_name"],
        "wheelbase": common_parameters["wheelbase"],
        "delta_max_deg": common_parameters["delta_f_max_deg"],
        "v_max": common_parameters["v_max"],
        "a_max": common_parameters["a_max"],
        "speed_kp": float(speed_pi[0]),
        "speed_ki": float(speed_pi[1]),
        "speed_cap": float(common_parameters.get("speed_cap", 0.0)),
    }


def _control_chain_nodes(options, params_file, common_parameters, ros_log_args,
                         speed_pi=(0.0, 0.0)):
    """adapter / actuation / lower controller Nodes."""
    nodes = []
    for node in _requested_chain_nodes(options):
        actuation = node["package"] == _ACTUATION_NODE[0]
        nodes.append(Node(
            package=node["package"],
            executable=node["executable"],
            name=node["name"],
            output="screen",
            ros_arguments=ros_log_args,
            parameters=(
                [_shared_node_parameters(node["name"], common_parameters, speed_pi)]
                if actuation
                else [params_file, _chain_node_parameters(node["name"], common_parameters)]),
        ))
    return nodes


def _control_chain_summary(options, ego_role_name, planner):
    return (
        f"[SNU-TAXI-AD-CARLA] control chain: {planner}_planner -> "
        f"/planning/{ego_role_name}/command (accel, curvature) -> actuation -> "
        f"/control/{ego_role_name}/command -> lower={options['lower_controller']} -> "
        f"carla_control_adapter -> /carla/{ego_role_name}/vehicle_control_cmd")


def _sampling_planner_node(context, ego_role_name, map_dir, vehicle, ros_log_args):
    """snu_taxi_sampling_planner: cruise from v_nom:= (else the yaml vehicle_v_nom)."""
    params = {
        "use_sim_time": True,
        "ego_role_name": ego_role_name,
        "map_dir": map_dir,
        "v_nom": float(vehicle.get("vehicle_v_nom", 5.56)),
    }
    goal_x = LaunchConfiguration("goal_x").perform(context).strip()
    goal_y = LaunchConfiguration("goal_y").perform(context).strip()
    if goal_x and goal_y and not LaunchConfiguration("lap_route").perform(context).strip():
        params["goal_x"] = float(goal_x)
        params["goal_y"] = float(goal_y)
    return Node(
        package="snu_taxi_sampling_planner",
        executable="sampling_planner_node",
        name="sampling_planner",
        output="screen",
        emulate_tty=True,
        ros_arguments=ros_log_args,
        parameters=[params],
    )


def _rl_planner_process(context, ego_role_name, map_dir):
    """snu_taxi_rl_planner under the venv python that has torch (not a Node:
    the ament entry point would run under the system python)."""
    rl = _rl_settings(context)
    goal_x = LaunchConfiguration("goal_x").perform(context).strip()
    goal_y = LaunchConfiguration("goal_y").perform(context).strip()
    params = {
        "use_sim_time": "true",
        "ego_role_name": ego_role_name,
        "plant2_root": str(rl["plant2_root"]),
        "checkpoint": str(rl["checkpoint"]),
        "device": rl["device"],
        "map_dir": map_dir,
        "town": LaunchConfiguration("town").perform(context),   # BEV checkpoints: <town>.h5 of plant2_root
        "speed_limit_kmh": f"{rl['speed_limit_kmh']:.3f}",
        "v_max": f"{rl['speed_limit_kmh'] / 3.6 * 1.2:.3f}",
        "safety_projection": str(rl["safety_projection"]).lower(),
    }
    extra = LaunchConfiguration("rl_extra_drivable").perform(context).strip()
    if extra:
        params["extra_drivable_file"] = str(Path(extra).expanduser())
    record = LaunchConfiguration("rl_record").perform(context).strip()
    if record:
        params["record_path"] = str(Path(record).expanduser())
    if goal_x and goal_y and not LaunchConfiguration("lap_route").perform(context).strip():
        params["goal_x"] = f"{float(goal_x):.3f}"
        params["goal_y"] = f"{float(goal_y):.3f}"
    cmd = [str(rl["python"]), "-u", "-m", "snu_taxi_rl_planner.node", "--ros-args",
           "-r", "__node:=rl_planner"]
    for key, value in params.items():
        cmd += ["-p", f"{key}:={value}"]
    level = (LaunchConfiguration("planning_log_level").perform(context).strip()
             or LaunchConfiguration("log_level").perform(context))
    cmd += ["--log-level", f"rl_planner:={level}"]
    print(f"[SNU-TAXI-AD-CARLA] planner:=rl checkpoint {rl['checkpoint']} "
          f"({rl['device']}, {rl['speed_limit_kmh']:.0f} km/h, "
          f"safety projection {'on' if rl['safety_projection'] else 'off'})", flush=True)
    return ExecuteProcess(cmd=cmd, output="screen", name="rl_planner")


def _create_planner_action(context):
    bringup_pkg = get_package_share_directory("snu_taxi_bringup")
    log_level = LaunchConfiguration("log_level").perform(context)
    ros_log_args = ["--log-level", log_level]
    for module, loggers in MODULE_LOGGERS.items():
        level = LaunchConfiguration(f"{module}_log_level").perform(context)
        for logger in loggers if level else []:
            ros_log_args += ["--log-level", f"{logger}:={level}"]
    snu_taxi_ad_config_path = os.path.join(bringup_pkg, "config", "snu_taxi_ad_params.yaml")
    snu_taxi_ad_defaults = _load_bringup_defaults(snu_taxi_ad_config_path)
    vehicle = dict(
        snu_taxi_ad_defaults.get(_VEHICLE_SECTION, {}).get("ros__parameters", {}))
    vehicle.update(_pedal_map_parameters(
        os.path.join(bringup_pkg, "config"),
        LaunchConfiguration("pedal_map").perform(context).strip()))
    ego_role_name = LaunchConfiguration("ego_role_name").perform(context)
    localization_odometry_topic = f"/localization/{ego_role_name}/odometry"
    # CARLA ground truth straight to the planners (no detector model, no
    # tracker, no range limit): object_detection_node publishes every non-ego
    # object on /perception/objects. Each planner crops its own input region.
    detection_parameters = [{
        "use_sim_time": True,
        "ego_role_name": ego_role_name,
    }]

    # ── ego pose ────────────────────────────────────────────────────────────
    # GT localization: perception's localization_node republishes
    # CARLA's ego odometry on /localization/<ego>/odometry. Everything
    # downstream (planners, route_planner) reads that one boundary
    # topic, so a real estimator later only has to publish the same topic.
    localization_node = Node(
        package="snu_taxi_perception",
        executable="localization_node",
        name="localization",
        output="screen",
        ros_arguments=ros_log_args,
        parameters=[{
            "use_sim_time": True,
            "ego_role_name": ego_role_name,
            "output_odometry_topic": localization_odometry_topic,
        }],
    )
    # The town's map folder, so route_planner never plans on the WRONG map —
    # routes on a mismatched export land on phantom roads → the ego is
    # perpetually off-route → constant re-search.
    _town_name = LaunchConfiguration("town").perform(context)
    _route_map_dir = _map_dir(context)
    if not _route_map_dir:
        raise RuntimeError(
            f"town {_town_name} has no offline map folder (_TOWN_MAP_DIRS) — "
            "pass map_dir:=<folder>")
    print(
        f"[SNU-TAXI-AD-CARLA] route_planner offline map: town={_town_name} -> "
        f"{_route_map_dir}",
        flush=True,
    )
    # Waypoint driving: drive_waypoints.py walks an ordered route file,
    # publishing one GoalRequest at a time and advancing to the next waypoint
    # before the planner slows down for the current goal. A file path (the
    # eval harness passes an absolute one).
    _lap_route = LaunchConfiguration("lap_route").perform(context).strip()
    if _lap_route:
        _lap_route = os.path.abspath(os.path.expanduser(_lap_route))
        if not os.path.isfile(_lap_route):
            raise RuntimeError(f"lap_route not found: {_lap_route}")
    # Cruise: v_nom:= for any run, else the yaml vehicle_v_nom. v_max keeps the
    # yaml v_max/v_nom ratio unless v_max:= is given.
    _cruise = _cruise_speed_overrides(
        _optional_float_override(context, "v_nom"),
        _optional_float_override(context, "v_max"), vehicle)
    if _cruise:
        vehicle.update(_cruise)
        print("[SNU-TAXI-AD-CARLA] cruise: " + " ".join(
            f"{key.removeprefix('vehicle_')}={value:.2f}"
            for key, value in _cruise.items()) + " m/s", flush=True)

    # Optional startup goal: goal_x/goal_y (map frame [m]) commit a goal route
    # on the first odometry fix — same as an RViz 2D Goal Pose click, but
    # reproducible from the command line. goal_yaw_deg optionally disambiguates
    # the goal lane direction. An RViz click later replaces this goal as usual.
    # A lap route owns the goal sequence outright, so the seed is skipped:
    # otherwise the ego commits a route toward goal_x/goal_y for the first
    # fraction of a second and can set off the wrong way.
    _initial_goal_params = {}
    _goal_x = LaunchConfiguration("goal_x").perform(context).strip()
    _goal_y = LaunchConfiguration("goal_y").perform(context).strip()
    _goal_yaw = LaunchConfiguration("goal_yaw_deg").perform(context).strip()
    if _lap_route:
        print(f"[SNU-TAXI-AD-CARLA] lap route: {_lap_route} (goal_x/goal_y ignored)",
              flush=True)
    elif _goal_x and _goal_y:
        _initial_goal_params = {
            "initial_goal_x": float(_goal_x),
            "initial_goal_y": float(_goal_y),
        }
        if _goal_yaw:
            _initial_goal_params["initial_goal_yaw_deg"] = float(_goal_yaw)
        print(
            f"[SNU-TAXI-AD-CARLA] initial goal: ({_goal_x}, {_goal_y})"
            f"{' yaw=' + _goal_yaw if _goal_yaw else ''}",
            flush=True,
        )
    route_node = Node(
        package="snu_taxi_route_planner",
        executable="route_planner_node",
        name="route_planner",
        output="screen",
        ros_arguments=ros_log_args,
        parameters=[{
            "use_sim_time": True,
            "ego_role_name": ego_role_name,
            "map_dir": _route_map_dir,
            **_initial_goal_params,
            "auto_goal_distance_m": ParameterValue(
                LaunchConfiguration("auto_goal_distance"), value_type=float),
            # Re-plan every 3m of travel so the forward route keeps EXTENDING as
            # the ego advances (fixes "reaches the first goal then stops" — the
            # old 100000 froze the forward walk at the first odom pose). Route
            # STABILITY under mid-turn wobble is now handled properly by the
            # sticky start-lane in route_planner (reuses the committed route's
            # lane within ~2.5m instead of re-snapping to nearest), so a small
            # deviation no longer flips the route — we no longer need the blunt
            # freeze. First-odom + explicit RViz goal replans still fire.
            "reroute_trigger_distance_m": 3.0,
        }],
    )
    rviz_goal_adapter_node = Node(
        package="snu_taxi_route_planner",
        executable="rviz_goal_adapter.py",
        name="rviz_goal_adapter",
        output="screen",
        ros_arguments=ros_log_args,
        parameters=[{
            "use_sim_time": True,
            "ego_role_name": ego_role_name,
        }],
    )
    # RViz "Publish Point" (/clicked_point) → point goal (no heading): the
    # route planner picks the nearest lane and uses its direction.
    point_goal_adapter_node = Node(
        package="snu_taxi_bringup",
        executable="point_goal_adapter.py",
        name="point_goal_adapter",
        output="screen",
        ros_arguments=ros_log_args,
        parameters=[{
            "use_sim_time": True,
            "ego_role_name": ego_role_name,
        }],
    )
    # Control chain (validated already by _preflight_control_chain).
    control_options = _resolve_control_options(context)
    common_parameters = _chain_common_parameters(vehicle, ego_role_name)
    if _resolve_planner(context) == "rl":
        # cruises at the RL speed limit (overspeed guard of the chain)
        common_parameters["v_max"] = (
            _rl_settings(context)["speed_limit_kmh"] / 3.6 * 1.2)
    # speed_cap_mps:=X (same for every planner): actuation cuts the accel
    # command to <= 0 at or above X. The chain's v_max (actuation speed
    # reference ceiling, adapter overspeed guard v_max + margin) is X + 1 m/s
    # for every planner: the actuation reference stays within 1 m/s of the
    # measured speed, so a ceiling AT X zeroed the feed-forward from X - 1
    # (7.33 m/s) and the grade term braked (throttle / brake chatter seen
    # 2026-11-18 on G2 downhill).
    _speed_cap = _optional_float_override(context, "speed_cap_mps")
    if _speed_cap is not None and _speed_cap > 0.0:
        common_parameters["v_max"] = _speed_cap + 1.0
        common_parameters["speed_cap"] = _speed_cap
    control_chain_nodes = _control_chain_nodes(
        control_options,
        _control_params_file(),
        common_parameters,
        ros_log_args,
        _actuation_speed_pi(context),
    )
    detection_node = Node(
        package="snu_taxi_perception",
        executable="object_detection_node",
        name="object_detection_node",
        output="screen",
        ros_arguments=ros_log_args,
        parameters=detection_parameters,
    )
    drive_waypoints_node = Node(
        package="snu_taxi_bringup",
        executable="drive_waypoints.py",
        name="drive_waypoints",
        output="screen",
        ros_arguments=ros_log_args,
        parameters=[{
            "use_sim_time": True,
            "ego_role_name": ego_role_name,
            "route_file": _lap_route,
            # Decides on the SAME pose the planner drives on
            # (/localization/<ego>/odometry).
            "ego_odometry_topic": localization_odometry_topic,
            "advance_radius_m": ParameterValue(
                LaunchConfiguration("lap_advance_radius_m"), value_type=float),
        }],
    ) if _lap_route else None

    # Velocity arrows + km/h labels for the GT objects (pure ROS, no CARLA).
    velocity_viz_process = ExecuteProcess(
        cmd=[
            "python3", "-u",
            os.path.join(bringup_pkg, "scripts", "viz_object_velocities.py"),
        ],
        output="screen",
    )

    actions = [
        LogInfo(msg=(
            f"[SNU-TAXI-AD-CARLA] ego pose: GT -> {localization_odometry_topic}")),
        velocity_viz_process,
        localization_node,
        route_node,
        rviz_goal_adapter_node,
        point_goal_adapter_node,
        detection_node,
    ]
    if drive_waypoints_node is not None:
        actions.append(drive_waypoints_node)
    _planner = _resolve_planner(context)
    actions.append(LogInfo(
        msg=_control_chain_summary(control_options, ego_role_name, _planner)))
    if _planner == "sampling":
        planner_nodes = [_sampling_planner_node(
            context, ego_role_name, _route_map_dir, vehicle, ros_log_args)]
    else:
        planner_nodes = [_rl_planner_process(context, ego_role_name, _route_map_dir)]
    actions.append(
        TimerAction(
            period=float(
                LaunchConfiguration("controller_start_delay").perform(context)),
            actions=[*planner_nodes, *control_chain_nodes],
        )
    )
    return actions


def _snap_spawn_to_map(host, port, timeout, town, x, y, z):
    for path in _carla_pythonpath().split(":"):
        if path and path not in sys.path:
            sys.path.insert(0, path)

    import carla

    try:
        def _to_ros_spawn(transform, extra_z=0.0):
            return {
                "x": float(transform.location.x),
                "y": float(-transform.location.y),
                "z": float(transform.location.z) + 0.3 + extra_z,
                "yaw_deg": float(-transform.rotation.yaw),
            }

        def _slope_clearance(waypoint):
            # The ego spawns level, so on a grade its uphill end sits in the
            # road ("collision at spawn position" at 16 % on snu_eng_upper).
            # Lift by the rise over ~2.5 m (half a car). Grade comes from the
            # neighbours' z: waypoint pitch read 1.8 deg on a 17 % stretch.
            grade = 0.0
            for other in waypoint.next(2.0) + waypoint.previous(2.0):
                grade = max(grade, abs(
                    other.transform.location.z - waypoint.transform.location.z) / 2.0)
            return 2.5 * grade

        client = carla.Client(host, port)
        client.set_timeout(timeout)
        world = client.get_world()
        current_town = world.get_map().name
        if town and not _town_matches(current_town, town):
            world = client.load_world(town)
        world_map = world.get_map()
        # spawn_x/y are ROS map coordinates; CARLA's y is flipped.
        requested = carla.Location(x=float(x), y=-float(y), z=float(z))
        waypoint = world_map.get_waypoint(
            requested,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        # Horizontal distance: the requested z (spawn_z) knows nothing about
        # the road height, which reaches tens of metres on hilly maps.
        if (
            waypoint is not None and
            waypoint.transform.location.distance_2d(requested) <= 1.5 and
            not waypoint.is_junction
        ):
            return _to_ros_spawn(waypoint.transform, _slope_clearance(waypoint))
        # No driving lane within 1.5 m (or a junction): the caller keeps the
        # requested pose rather than moving the ego somewhere else.
        return None
    except Exception:
        return None


def _is_stale_scenario_role(role_name, ego_role_name):
    # traffic_* included: spawn_traffic.py destroys its vehicles on clean
    # teardown, but a killed/hung run leaves them and they would stack up
    # across relaunches (the new run only keeps min_gap from them).
    return (
        role_name == ego_role_name
        or role_name.startswith("parked_")
        or role_name.startswith("traffic_")
    )


def _is_stale_orphan_sensor(actor_type, role_name, has_parent, sensor_role_names):
    return (
        actor_type.startswith("sensor.")
        and not has_parent
        and role_name in sensor_role_names
    )


def _cleanup_stale_scenario_actors(
    host, port, timeout, ego_role_name, sensor_role_names
):
    """Remove actors left by an interrupted previous SNU Taxi scenario launch."""
    for path in _carla_pythonpath().split(":"):
        if path and path not in sys.path:
            sys.path.insert(0, path)

    import carla

    client = carla.Client(host, port)
    client.set_timeout(timeout)
    world = client.get_world()
    # A fresh client sees no actors until its first snapshot. When the previous
    # run was killed hard the world is still synchronous with nobody ticking, so
    # wait_for_tick() times out — tick once ourselves then (nobody else is), or
    # the leftovers stay invisible and pile up run after run.
    try:
        world.wait_for_tick(1.0)
    except RuntimeError:
        settings = world.get_settings()
        if settings.synchronous_mode:
            world.tick()
            # Synchronous with nobody ticking is what a killed run leaves behind.
            # Reset it here: otherwise the next bridge records "synchronous" as
            # the original state, restores that on exit, and CARLA stays frozen
            # between runs from then on.
            settings.synchronous_mode = False
            world.apply_settings(settings)
    actors = list(world.get_actors())
    root_ids = {
        actor.id
        for actor in actors
        if _is_stale_scenario_role(
            str(actor.attributes.get("role_name", "")), ego_role_name
        )
    }
    selected = []
    for actor in actors:
        role_name = str(actor.attributes.get("role_name", ""))
        if _is_stale_orphan_sensor(
            actor.type_id,
            role_name,
            actor.parent is not None,
            sensor_role_names,
        ):
            selected.append(actor)
            continue
        current = actor
        while current is not None:
            if current.id in root_ids:
                selected.append(actor)
                break
            current = current.parent

    # Destroy attached sensors first. A vehicle destroy also removes children,
    # but explicit ordering avoids stale sensor actors in interrupted runs.
    selected.sort(key=lambda actor: actor.type_id.startswith("vehicle."))
    destroyed = []
    for actor in selected:
        try:
            if actor.destroy():
                destroyed.append((actor.id, actor.type_id))
        except RuntimeError:
            pass
    return destroyed


def _prepare_spawn_config(context):
    bringup_pkg = get_package_share_directory("snu_taxi_bringup")
    # Selectable ego config JSON (vehicle + fixed sensors; cameras/lidars come
    # from the sensor profile). Bare filename resolves under config/; abs path ok.
    ego_config = LaunchConfiguration("ego_config").perform(context)
    template_path = (
        ego_config if os.path.isabs(ego_config)
        else os.path.join(bringup_pkg, "config", ego_config))
    sensor_profile_path, sensor_profile = _load_sensor_profile()

    with open(template_path, "r", encoding="utf-8") as handle:
        config = json.load(handle)

    objects = config.get("objects", [])
    ego_vehicle = next(
        (obj for obj in objects if obj.get("type", "").startswith("vehicle.")),
        None,
    )
    if ego_vehicle is None:
        raise RuntimeError("ego_vehicle.json must contain a vehicle object")

    if not any(
        obj.get("type") == "sensor.pseudo.objects" and obj.get("id") == "objects"
        for obj in objects
    ):
        objects.insert(0, {"type": "sensor.pseudo.objects", "id": "objects"})
    # /carla/actor_list: the CARLA GT object relay maps actor type_ids to
    # object classes with it.
    if not any(obj.get("type") == "sensor.pseudo.actor_list" for obj in objects):
        objects.insert(1, {"type": "sensor.pseudo.actor_list", "id": "actor_list"})

    ego_vehicle["id"] = LaunchConfiguration("ego_role_name").perform(context)
    ego_vehicle["type"] = LaunchConfiguration("vehicle_filter").perform(context)

    fixed_sensors = [
        sensor for sensor in ego_vehicle.get("sensors", [])
        if not sensor.get("type", "").startswith("sensor.camera")
        and not sensor.get("type", "").startswith("sensor.lidar")
    ]
    scenario_sensor_role_names = {
        str(sensor["id"])
        for sensor in sensor_profile["sensors"] + fixed_sensors
        if sensor.get("id") and sensor.get("type", "").startswith("sensor.")
    }

    cleanup_message = "[SNU-TAXI-AD-CARLA] stale scenario actor cleanup disabled"
    if _parse_bool_value(
        "cleanup_stale_scenario_actors",
        LaunchConfiguration("cleanup_stale_scenario_actors").perform(context),
    ):
        destroyed = _cleanup_stale_scenario_actors(
            LaunchConfiguration("carla_host").perform(context),
            int(LaunchConfiguration("carla_port").perform(context)),
            float(LaunchConfiguration("carla_timeout").perform(context)),
            ego_vehicle["id"],
            scenario_sensor_role_names,
        )
        cleanup_message = (
            "[SNU-TAXI-AD-CARLA] removed stale scenario actors before spawn: "
            f"count={len(destroyed)} ids={[actor_id for actor_id, _ in destroyed]}"
        )

    ego_vehicle["sensors"] = copy.deepcopy(sensor_profile["sensors"]) + fixed_sensors

    _apply_camera_overrides(
        ego_vehicle["sensors"],
        LaunchConfiguration("camera_image_size_x_override").perform(context),
        LaunchConfiguration("camera_image_size_y_override").perform(context),
        LaunchConfiguration("camera_sensor_tick_override").perform(context),
    )

    camera_keep = _camera_spawn_keep(context, sensor_profile)
    spawn_lidar = LaunchConfiguration("spawn_lidar").perform(context).lower() == "true"
    spawn_gnss = LaunchConfiguration("spawn_gnss").perform(context).lower() == "true"
    spawn_imu = LaunchConfiguration("spawn_imu").perform(context).lower() == "true"

    filtered_sensors = []
    for sensor in ego_vehicle.get("sensors", []):
        sensor_type = sensor.get("type", "")
        if sensor_type.startswith("sensor.camera") and not camera_keep(
            sensor.get("id", "")
        ):
            continue
        if sensor_type.startswith("sensor.lidar") and not spawn_lidar:
            continue
        if sensor_type == "sensor.other.gnss" and not spawn_gnss:
            continue
        if sensor_type == "sensor.other.imu" and not spawn_imu:
            continue
        filtered_sensors.append(sensor)
    ego_vehicle["sensors"] = filtered_sensors

    spawn_x = float(LaunchConfiguration("spawn_x").perform(context))
    spawn_y = float(LaunchConfiguration("spawn_y").perform(context))
    spawn_z = float(LaunchConfiguration("spawn_z").perform(context))
    spawn_yaw_deg = math.degrees(float(LaunchConfiguration("spawn_yaw").perform(context)))

    if LaunchConfiguration("snap_spawn_to_map").perform(context).lower() == "true":
        snapped = _snap_spawn_to_map(
            LaunchConfiguration("carla_host").perform(context),
            int(LaunchConfiguration("carla_port").perform(context)),
            float(LaunchConfiguration("carla_timeout").perform(context)),
            LaunchConfiguration("town").perform(context),
            spawn_x,
            spawn_y,
            spawn_z,
        )
        if snapped is not None:
            spawn_x = snapped["x"]
            spawn_y = snapped["y"]
            spawn_z = max(snapped["z"], spawn_z)  # keep requested z if higher (elevated surface)
            spawn_yaw_deg = snapped["yaw_deg"]
        else:
            print(
                "[SNU-TAXI-AD-CARLA] WARNING: snap_spawn_to_map found no driving "
                f"lane within 1.5 m of ({spawn_x:.2f}, {spawn_y:.2f}) outside a "
                "junction (or CARLA could not be queried); spawning at the "
                "requested pose as given (spawn_z is not lifted to the road)",
                flush=True,
            )

    spawn_point = ego_vehicle.setdefault("spawn_point", {})
    spawn_point["x"] = spawn_x
    spawn_point["y"] = spawn_y
    spawn_point["z"] = spawn_z
    spawn_point["roll"] = 0.0
    spawn_point["pitch"] = 0.0
    spawn_point["yaw"] = spawn_yaw_deg

    with tempfile.NamedTemporaryFile(
        mode="w",
        prefix="snu_taxi_spawn_",
        suffix=".json",
        delete=False,
        encoding="utf-8",
    ) as handle:
        json.dump(config, handle, indent=2)
        handle.write("\n")
        generated_path = handle.name

    actions = [
        SetLaunchConfiguration("spawn_objects_file", generated_path),
        SetLaunchConfiguration(
            "scenario_sensor_role_names",
            ",".join(sorted(scenario_sensor_role_names)),
        ),
        LogInfo(
            msg=(
                f"[SNU-TAXI-AD-CARLA] spawn=({spawn_x:.2f}, {spawn_y:.2f}, {spawn_z:.2f}) "
                f"yaw={spawn_yaw_deg:.1f}deg town={LaunchConfiguration('town').perform(context)} "
                f"sensor profile {sensor_profile['name']} ({sensor_profile_path})"
            )
        ),
        LogInfo(msg=cleanup_message),
    ]
    return actions


def generate_launch_description():
    bringup_pkg = get_package_share_directory("snu_taxi_bringup")
    bringup_defaults = _load_bringup_defaults(
        os.path.join(bringup_pkg, "config", "carla_scene_params.yaml"))
    carla_pythonpath = _carla_pythonpath()

    # ── Launch Arguments ────────────────────────────────────────────────────
    args = [
        # Controller Overrides
        DeclareLaunchArgument("speed_cap_mps", default_value="",
            description="공통 속도 상한 [m/s] (shared): 이 속도 이상이면 actuation이 가속 명령을 0 이하로 자르고, "
                        "체인 v_max(속도 기준 상한, adapter 과속 보호)도 이 값. 비우면 끔"),
        DeclareLaunchArgument("map_dir", default_value="",
            description="offline map 폴더: route_planner 가 lane 을 여기서 읽음. "
                        "상대 경로면 snu_taxi_offline_map/assets/ 아래. 비우면 town별 폴더 "
                        "(_TOWN_MAP_DIRS) — 지도를 다시 import 하면 함께 갱신"),
        # Planner
        DeclareLaunchArgument("planner", default_value="sampling",
            description="local planner: sampling (규칙 기반 샘플링 플래너, "
                        "snu_taxi_sampling_planner, 기본) | rl (PlanT-Flow 학습 정책, "
                        "snu_taxi_rl_planner). 둘 다 같은 입력을 받아 (가속도, 곡률)을 냄"),
        DeclareLaunchArgument("plant2_root", default_value="",
            description="planner:=rl — SNU_Tak 학습 repo 경로. 비우면 <ws>/src/SNU_Tak"),
        DeclareLaunchArgument("rl_checkpoint", default_value="",
            description="planner:=rl — 정책 체크포인트(.pt). 상대 경로는 plant2_root 기준. "
                        f"비우면 {_RL_DEFAULT_CHECKPOINT} (라운드 8 RL 700)"),
        DeclareLaunchArgument("rl_python", default_value="",
            description="planner:=rl — torch가 깔린 python. 비우면 ~/venvs/plant2/bin/python"),
        DeclareLaunchArgument("rl_speed_limit_kmh", default_value="30.0",
            description="planner:=rl — 정책 입력 제한속도 [km/h]"),
        DeclareLaunchArgument("rl_device", default_value="cuda",
            description="planner:=rl — torch device (cuda | cpu)"),
        DeclareLaunchArgument("rl_extra_drivable", default_value="",
            description="RL 주행 가능 래스터에 더할 차선 파일 (lanes: [{points, width}], 예: xodr 갓길·주차 차선). 비우면 graph.yaml 주행 차선만"),
        DeclareLaunchArgument("rl_record", default_value="",
            description="planner:=rl — 결정마다 (시각, pose, 행동, 관측) 을 이 .npy 로 저장 (종료 시). 비우면 끔"),
        DeclareLaunchArgument("rl_safety_projection", default_value="true",
            description="planner:=rl — 학습 환경과 같은 규칙 기반 종방향 안전 투영 (TTC < 2 s)"),
        # Lower controller of the chain
        DeclareLaunchArgument("lower_controller", default_value="legacy",
            description="하위 제어기 (actuation 명령 -> throttle/brake/바퀴각): "
                        "legacy (페달 맵 기반 스로틀/브레이크, 기본) | none "
                        "(띄우지 않음 — 다른 노드를 따로 실행)"),

        # CARLA Connection / World
        DeclareLaunchArgument("carla_host",     default_value="localhost",
            description="CARLA 서버 IP"),
        DeclareLaunchArgument("carla_port",     default_value="2000",
            description="CARLA 서버 포트"),
        DeclareLaunchArgument("carla_timeout",  default_value="10",
            description="CARLA 연결 타임아웃 (s)"),
        DeclareLaunchArgument("town",           default_value="snu_eng_upper",
            description="CARLA 맵 (기본: snu_eng_upper)"),
        DeclareLaunchArgument("fixed_delta_seconds", default_value="0.05",
            description="CARLA 시뮬레이션 타임스텝 (dt, bridge는 항상 동기 모드). "
                        "센서 profile의 sensor_tick 0.05는 이 기본값에 맞춘 값"),
        DeclareLaunchArgument("bridge_max_real_time_factor", default_value="1.0",
            description="동기 모드에서 시뮬레이션 시간이 벽시계보다 빨라지는 상한(RTF). 빠른 머신에서 "
                        "tick이 실시간을 앞서면 벽시계 기준 노드가 시뮬레이션 1초당 받는 연산이 줄어든다. "
                        "0이면 제한 없음 (bag 고속 처리용)"),

        # Ego Vehicle Spawn
        DeclareLaunchArgument("ego_config",     default_value="ego_vehicle.json",
            description="ego 차량·고정 센서 구성 JSON (config/ 내 파일명 또는 절대경로). "
                        "카메라·LiDAR는 config/sensor_profiles/zoox_ot128_2_qt128_2_realtime.yaml에서 온다"),
        DeclareLaunchArgument("ego_role_name",  default_value="ego_vehicle",
            description="CARLA ego vehicle role name"),
        DeclareLaunchArgument("spawn_x",        default_value="110.829",
            description="ego 스폰 X (ROS map 좌표, snu_eng_upper 기본 출발점: 남쪽 루프 동측 북행 road16)"),
        DeclareLaunchArgument("spawn_y",        default_value="-19.024",
            description="ego 스폰 Y (ROS map 좌표, snap_spawn_to_map으로 주행 차선에 정렬)"),
        DeclareLaunchArgument("spawn_yaw",      default_value="1.591293",
            description="ego 스폰 yaw (rad, snap_spawn_to_map 사용 시 차선 방향으로 자동 정렬)"),
        DeclareLaunchArgument("spawn_z",        default_value="0.3",
            description="ego 스폰 Z (m). 높은 표면에서 출발하면 올림(예: 1.5). snap z와 max로 적용"),
        DeclareLaunchArgument("snap_spawn_to_map", default_value="true",
            description="요청 spawn 좌표를 가장 가까운 driving waypoint로 스냅 (1.5 m 안에 "
                        "교차로 밖 주행 차선이 없으면 요청 좌표 그대로)"),
        DeclareLaunchArgument("vehicle_filter", default_value="vehicle.snu.zoox",
            description="CARLA 차량 모델 필터 (4WS 독립조향 zoox)"),
        DeclareLaunchArgument("cleanup_stale_scenario_actors", default_value="true",
            description="시작 전에 이전 ego와 parked actor 및 부착 센서를 직접 제거"),

        # Ego Sensors
        # Off by default: perception is CARLA GT, so no node reads a camera or a
        # LiDAR. Turn them on for RViz views or recordings only.
        DeclareLaunchArgument("spawn_rgb_camera", default_value="false",
            description="ego vehicle RGB 카메라 스폰 여부 (기본 false = chase 포함 전체 off. "
                        "읽는 노드가 없어 RViz 화면·녹화용으로만 켠다)"),
        DeclareLaunchArgument("spawn_chase_camera", default_value="true",
            description="chase 카메라(viz 전용, 1280x720) 스폰 여부. false면 "
                        "RViz Chase Camera 패널과 리포트 영상이 비지만 렌더 비용을 "
                        "아낀다 — 헤드리스 실행이나 GPU가 빠듯할 때"),
        DeclareLaunchArgument("spawn_camera_ids", default_value="",
            description="스폰할 카메라 sensor_id 화이트리스트 (콤마 구분). "
                        "비어 있으면 sensor profile의 카메라 전체. 예: "
                        "front_camera,chase_camera — 소비하지 않는 surround "
                        "카메라의 렌더/발행 비용을 없앨 때 사용"),
        # 640x360 by default. No node reads a camera (GT perception) — the
        # surround views are there for RViz and bag recording, and rendering six
        # of them at 960x540 buys nothing. Cameras with ignore_camera_overrides (the
        # chase view) keep their native size.
        # Pass "" to restore every camera to its sensor-profile size.
        DeclareLaunchArgument("camera_image_size_x_override", default_value="640",
            description="카메라 width override. 비어 있으면 sensor profile 값 사용"),
        DeclareLaunchArgument("camera_image_size_y_override", default_value="360",
            description="카메라 height override. 비어 있으면 sensor profile 값 사용"),
        DeclareLaunchArgument("camera_sensor_tick_override", default_value="",
            description="비어 있으면 sensor profile 카메라 sensor_tick 사용"),
        DeclareLaunchArgument("spawn_lidar", default_value="false",
            description="ego vehicle LiDAR 스폰 여부 (기본 false: 읽는 노드가 없음. "
                        "RViz 점군·녹화용으로만 켠다)"),
        DeclareLaunchArgument("spawn_gnss", default_value="true",
            description="ego vehicle GNSS 스폰 여부"),
        DeclareLaunchArgument("spawn_imu", default_value="true",
            description="ego vehicle IMU 스폰 여부"),

        # Goal Helpers / Route Source
        DeclareLaunchArgument("auto_goal_distance", default_value="320.0",
            description="goal 미지정 시 route_planner가 successor 따라 자동 생성할 전방 거리 (m)"),
        # Same default goal as run_snu_taxi.sh, so a bare launch and the script
        # plan the same route. Empty falls back to auto_goal_distance (a
        # successor-following goal straight ahead).
        DeclareLaunchArgument("goal_x", default_value="-48.0",
            description="시작 시 목표 x (map frame, m). goal_y와 함께 주면 첫 odom에서 "
                        "전역경로를 확정하고 출발 (RViz 클릭과 동일, 이후 클릭으로 갱신 가능). "
                        "비우면 auto_goal_distance로 자동 생성"),
        DeclareLaunchArgument("goal_y", default_value="554.0",
            description="시작 시 목표 y (map frame, m). 기본 = snu_eng_upper 북서측 road0"),
        DeclareLaunchArgument("lap_route", default_value="",
            description="waypoint 경로 파일 경로. 주면 drive_waypoints 노드가 goal을 "
                        "순서대로 쏴서 경로를 따라 자율주행하고 마지막 waypoint에서 "
                        "멈춘다. 주면 goal_x/goal_y는 무시됨"),
        DeclareLaunchArgument("v_nom", default_value="",
            description="순항 속도 [m/s]. 모든 주행에 적용되고 "
                        "v_max는 snu_taxi_ad_params.yaml의 v_max/v_nom 비율로 따라감. "
                        "비우면 yaml의 vehicle_v_nom (5.56)"),
        DeclareLaunchArgument("pedal_map", default_value="pedal_map_zoox.yaml",
            description="저수준 페달 맵 표 파일 경로 (가속도 명령 -> throttle/brake). "
                        "상대 경로는 snu_taxi_bringup의 config/ 기준. 모든 planner가 공유하는 "
                        "하위 제어기가 쓴다"),
        DeclareLaunchArgument("actuation_speed_kp", default_value="0.0",
            description="actuation 속도 PI 비례 이득 [1/s]. 기본 0 (끔): 속도 피드백은 "
                        "planner 층에 있고(RL은 매 결정 속도 관측, sampling은 속도 P항) "
                        "두 번째 속도 루프는 과제동을 냈다"),
        DeclareLaunchArgument("actuation_speed_ki", default_value="0.0",
            description="actuation 속도 PI 적분 이득 [1/s^2]. 기본 0 (끔)"),
        DeclareLaunchArgument("v_max", default_value="",
            description="제어 체인 속도 상한 [m/s] (actuation 기준 속도 상한, 어댑터 과속 "
                        "보호). 비우면 v_nom에 yaml의 v_max/v_nom 비율을 곱한 값 (v_nom도 비우면 "
                        "yaml의 vehicle_v_max 8.33). v_nom보다 작으면 시작 시 오류. "
                        "planner:=rl 은 rl_speed_limit_kmh를 따름. speed_cap_mps가 있으면 그쪽이 이김"),
        DeclareLaunchArgument("lap_advance_radius_m", default_value="30.0",
            description="waypoint 이 거리 안에 들면 다음 goal로 넘어간다 [m]. "
                        "플래너가 goal 앞에서 감속하기 전에 넘어가도록 충분히 크게"),
        DeclareLaunchArgument("goal_yaw_deg", default_value="",
            description="시작 목표의 진행 방향 (deg, 선택). 비우면 방향 무관 최근접 차선 선택"),

        # Scenario / Traffic Setup
        DeclareLaunchArgument("spawn_parked_vehicles", default_value="false",
            description="정지 차량 배치 모드: true 지도의 주차 차선에 ego 출발점 "
                        "기준 앞 parked_vehicle_ahead_m·뒤 parked_vehicle_behind_m 구간을 "
                        "parked_vehicle_occupancy 비율로 채움(버스 정류장 앞은 비움), "
                        "false 배치 안 함"),
        DeclareLaunchArgument("parked_vehicle_ahead_m",
            default_value=str(bringup_defaults.get("parked_vehicle_ahead_m", 150.0)),
            description="ego 출발점에서 진행 방향으로 주차 차량을 채울 거리 (m)"),
        DeclareLaunchArgument("parked_vehicle_behind_m",
            default_value=str(bringup_defaults.get("parked_vehicle_behind_m", 20.0)),
            description="ego 출발점 뒤쪽으로 주차 차량을 채울 거리 (m)"),
        DeclareLaunchArgument("parked_vehicle_occupancy",
            default_value=str(bringup_defaults.get("parked_vehicle_occupancy", 0.9)),
            description="주차 칸을 채울 확률 (0~1)"),
        DeclareLaunchArgument("parked_vehicle_bus_stop_margin_m",
            default_value=str(bringup_defaults.get("parked_vehicle_bus_stop_margin_m", 10.0)),
            description="버스 정류장 앞뒤로 비워 둘 거리 (m, 차선 방향)"),
        DeclareLaunchArgument("parked_vehicle_start_delay", default_value="9.0",
            description="ego spawn 이후 parked 차량 생성 프로세스 시작 지연(s)"),
        DeclareLaunchArgument("parked_vehicle_route_timeout", default_value="6.0",
            description="route topic 대기 시간 (s)"),
        DeclareLaunchArgument("parked_vehicle_min_actor_clearance", default_value="4.0",
            description="다른 차량(ego 등)과 이보다 가까운 칸은 비움 (m)"),
        DeclareLaunchArgument("traffic_vehicle_mix",
            default_value=_vehicle_mix_arg(
                bringup_defaults, "traffic_vehicle_mix",
                "vehicle.snu.bus_5511:4,vehicle.snu.bus_5513:4,vehicle.snu.bus_5516:4,"
                "vehicle.snu.bus_gwanak02:4,vehicle.snu.shuttle:4,vehicle.tesla.model3:4,"
                "vehicle.toyota.prius:2,vehicle.nissan.patrol_2021:2,"
                "vehicle.mercedes.coupe_2020:1,vehicle.audi.a2:1"),
            description="주행 트래픽 차종 가중치 'id:weight,...' — "
                        "carla_scene_params.yaml에서 조절"),
        DeclareLaunchArgument("parked_vehicle_mix",
            default_value=_vehicle_mix_arg(
                bringup_defaults, "parked_vehicle_mix",
                "vehicle.tesla.model3:4,vehicle.toyota.prius:2,"
                "vehicle.nissan.patrol_2021:2,vehicle.mercedes.coupe_2020:1,"
                "vehicle.audi.a2:1"),
            description="정지 차량 차종 가중치 'id:weight,...' — "
                        "carla_scene_params.yaml에서 조절"),
        DeclareLaunchArgument("parked_vehicle_seed", default_value="7",
            description="정지 차량 배치용 시드"),

        # Mixed traffic (dynamic GT obstacles)
        DeclareLaunchArgument("viz_gt_vehicles", default_value="true",
            description="맵 전체 차량 GT를 주황 큐브로 상시 표시"),
        DeclareLaunchArgument("spawn_traffic", default_value="false",
            description="정지+주행 혼합 트래픽 스폰 (주행차량은 TM autopilot, ~ego 속도)"),
        DeclareLaunchArgument("traffic_count",
            default_value=str(bringup_defaults.get("traffic_count", 24)),
            description="트래픽 차량 총 대수 (town별 값: carla_scene_params.yaml "
                        "traffic_town_overrides)"),
        DeclareLaunchArgument("traffic_moving_fraction",
            default_value=str(bringup_defaults.get("traffic_moving_fraction", 0.85)),
            description="주행 차량 비율 (나머지는 차선 위 정차; 24×0.85≈20대 주행)"),
        DeclareLaunchArgument("traffic_speed_kmh",
            default_value=str(bringup_defaults.get("traffic_speed_kmh", 7.5)),
            description="주행 기본 속도 [km/h] — ego 순항 7.8 미만으로 유지: "
                        "CV 예측·인지 지연 하에서 추월차 추돌은 회피 불가 판정이라 "
                        "ego보다 빠른 트래픽은 기본 금지 (빠른 시나리오는 인자로 명시)"),
        DeclareLaunchArgument("traffic_fast_fraction",
            default_value=str(bringup_defaults.get("traffic_fast_fraction", 0.5)),
            description="주행 차량 중 빠른 그룹 비율"),
        DeclareLaunchArgument("traffic_fast_factor",
            default_value=str(bringup_defaults.get("traffic_fast_factor", 1.0)),
            description="빠른 그룹 속도 배율 (기본 1.0 = ego보다 빠른 차 없음; "
                        "추월 시나리오 테스트 시 1.4 등으로 올려서 사용)"),
        DeclareLaunchArgument("traffic_slow_fraction",
            default_value=str(bringup_defaults.get("traffic_slow_fraction", 0.25)),
            description="주행 차량 중 느린 그룹 비율 (나머지는 ego 동속)"),
        DeclareLaunchArgument("traffic_slow_factor",
            default_value=str(bringup_defaults.get("traffic_slow_factor", 0.6)),
            description="느린 그룹 속도 배율 (8×0.6≈5 km/h)"),
        DeclareLaunchArgument("traffic_radius",
            default_value=str(bringup_defaults.get("traffic_radius", 150.0)),
            description="ego 주변 스폰 반경 [m]"),
        DeclareLaunchArgument("traffic_relocate_min_ego_gap",
            default_value=str(bringup_defaults.get("traffic_relocate_min_ego_gap", 60.0)),
            description="stuck mover 재배치 시 ego로부터의 최소 거리 [m]. 재배치된 차가 "
                        "ego 근처에 갑자기 나타나지 않고 멀리서 들어오게 함"),
        DeclareLaunchArgument("traffic_parked_vehicle_mix",
            default_value=_vehicle_mix_arg(
                bringup_defaults, "traffic_parked_vehicle_mix", ""),
            description="트래픽 중 차선 위 정차분만의 차종 가중치 'id:weight,...'. "
                        "비우면 traffic_vehicle_mix를 정차에도 쓴다 — "
                        "carla_scene_params.yaml에서 조절"),
        DeclareLaunchArgument("traffic_middle_lanes_only",
            default_value=str(bringup_defaults.get(
                "traffic_middle_lanes_only", True)).lower(),
            description="주행 트래픽이 방향별 맨 왼쪽/오른쪽 차선을 쓰지 않음 "
                        "(스폰·추월·교차로 출구 선택). 정지 트래픽은 바깥 차선도 사용. "
                        "false면 종전처럼 모든 차선 — carla_scene_params.yaml에서 조절"),
        DeclareLaunchArgument("traffic_seed",
            default_value=str(bringup_defaults.get("traffic_seed", 11)),
            description="트래픽 배치 시드"),

        # Logging
        DeclareLaunchArgument("log_level", default_value="info",
            description="ROS log level for SNU Taxi nodes (debug/info/warn/error)"),
        *[
            DeclareLaunchArgument(f"{module}_log_level", default_value="",
                description=f"ROS log level for {module} "
                            f"({', '.join(loggers)}); empty = log_level")
            for module, loggers in MODULE_LOGGERS.items()
        ],
        DeclareLaunchArgument("bridge_log_level", default_value="warn",
            description="ROS log level for carla_ros_bridge (default=warn to suppress per-actor spawn spam)"),
        DeclareLaunchArgument("rviz",           default_value="true",
            description="RViz2 시각화 실행 여부"),
        DeclareLaunchArgument("rviz_config",    default_value="snu_taxi_carla.rviz",
            description="RViz config 파일명 (snu_taxi_bringup rviz/ 아래) 또는 절대경로"),
        DeclareLaunchArgument("follow_spectator", default_value="true",
            description="CARLA spectator가 ego 차량을 따라가도록 설정"),
        DeclareLaunchArgument("spectator_follow_distance", default_value="18.0",
            description="ego 뒤쪽 spectator 거리 (m) — 대각선 뒤 먼 곳"),
        DeclareLaunchArgument("spectator_follow_height", default_value="10.0",
            description="ego 위쪽 spectator 높이 (m)"),
        DeclareLaunchArgument("spectator_follow_pitch", default_value="-25.0",
            description="spectator pitch (deg) — 높은 곳에서 내려다봄"),
        DeclareLaunchArgument("spectator_follow_yaw_offset", default_value="0.0",
            description="ego yaw에 더할 spectator yaw offset (deg) — 0=정후방 상공"),
        DeclareLaunchArgument("spectator_follow_hz", default_value="12.0",
            description="spectator 추종 갱신 주기 (Hz)"),
        DeclareLaunchArgument("controller_start_delay", default_value="5.5",
            description="플래너 시작 지연 시간 (s)"),
    ]

    parked_vehicle_script = os.path.join(bringup_pkg, "scripts", "spawn_parked_vehicles.py")
    cleanup_scenario_script = os.path.join(
        bringup_pkg, "scripts", "cleanup_scenario_actors.py"
    )
    spectator_follow_script = os.path.join(bringup_pkg, "scripts", "follow_ego_spectator.py")

    # ── CARLA ROS Bridge ─────────────────────────────────────────────────────
    carla_bridge_node = Node(
        package="carla_ros_bridge",
        executable="bridge",
        output="screen",
        # Default=warn to suppress "Created Traffic/TrafficLight(id=N)" spam.
        ros_arguments=["--log-level", LaunchConfiguration("bridge_log_level")],
        additional_env={
            "PYTHONFAULTHANDLER": "1",
            "PYTHONNOUSERSITE": "1",
            "PYTHONPATH": carla_pythonpath,
        },
        parameters=[{
            "use_sim_time":         True,
            "host":                 LaunchConfiguration("carla_host"),
            "port":                 LaunchConfiguration("carla_port"),
            "timeout":              LaunchConfiguration("carla_timeout"),
            "synchronous_mode":     True,
            "fixed_delta_seconds":  LaunchConfiguration("fixed_delta_seconds"),
            "synchronous_mode_max_real_time_factor": ParameterValue(
                LaunchConfiguration("bridge_max_real_time_factor"), value_type=float),
            "town":                 LaunchConfiguration("town"),
            "ego_vehicle_role_name": LaunchConfiguration("ego_role_name"),
            "register_all_sensors": True,
        }],
    )

    # ── CARLA Ego Vehicle Spawner ─────────────────────────────────────────────
    spawn_node = Node(
        package="carla_spawn_objects",
        executable="carla_spawn_objects",
        name="carla_spawn_ego",
        output="screen",
        additional_env={
            "PYTHONNOUSERSITE": "1",
            "PYTHONPATH": carla_pythonpath,
        },
        parameters=[{
            "use_sim_time": True,
            "objects_definition_file":
                LaunchConfiguration("spawn_objects_file"),
        }],
    )

    parked_vehicle_execute = ExecuteProcess(
        cmd=[
            "python3",
            "-u",
            parked_vehicle_script,
            "--host", LaunchConfiguration("carla_host"),
            "--port", LaunchConfiguration("carla_port"),
            "--timeout", LaunchConfiguration("carla_timeout"),
            "--role-name", LaunchConfiguration("ego_role_name"),
            "--ahead", LaunchConfiguration("parked_vehicle_ahead_m"),
            "--behind", LaunchConfiguration("parked_vehicle_behind_m"),
            "--occupancy", LaunchConfiguration("parked_vehicle_occupancy"),
            "--bus-stop-margin", LaunchConfiguration("parked_vehicle_bus_stop_margin_m"),
            "--route-timeout", LaunchConfiguration("parked_vehicle_route_timeout"),
            "--min-actor-clearance", LaunchConfiguration("parked_vehicle_min_actor_clearance"),
            "--vehicle-mix", LaunchConfiguration("parked_vehicle_mix"),
            "--seed", LaunchConfiguration("parked_vehicle_seed"),
        ],
        output="screen",
        additional_env={
            "PYTHONNOUSERSITE": "1",
            "PYTHONPATH": carla_pythonpath,
        },
        # Matched as a string so "1" also counts as on.
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("spawn_parked_vehicles"),
            "'.strip().lower() in ('true', '1')",
        ])),
    )

    # Starts after the ego spawn.
    parked_vehicle_process = TimerAction(
        period=LaunchConfiguration("parked_vehicle_start_delay"),
        actions=[parked_vehicle_execute],
    )

    # Mixed stationary/moving traffic (GT dynamic-obstacle testing): a
    # fraction drives on Traffic Manager autopilot at ~ego cruise speed, the
    # rest holds still in-lane. Regular actors → visible to the GT object
    # relay (/perception/objects with velocities).
    # 맵 전체 차량 GT 시각화 (주황 큐브 레이어, /viz/all_vehicles_gt)
    viz_veh_script = os.path.join(bringup_pkg, "scripts", "viz_all_vehicles_gt.py")
    viz_veh_process = TimerAction(
        period=12.0,
        actions=[
            ExecuteProcess(
                cmd=["python3", "-u", viz_veh_script,
                     "--host", LaunchConfiguration("carla_host"),
                     "--port", LaunchConfiguration("carla_port")],
                output="screen",
                # PYTHONPATH는 덮어쓰지 않는다 — 이 노드는 rclpy(ROS 경로)와
                # carla가 모두 필요하다. carla는 스크립트가 직접 찾고, 이 launch가
                # 찾은 경로를 SNU_TAXI_CARLA_PYTHONPATH로 넘겨 준다.
                additional_env={"SNU_TAXI_CARLA_PYTHONPATH": carla_pythonpath},
                respawn=True,
                respawn_delay=5.0,
                condition=IfCondition(LaunchConfiguration("viz_gt_vehicles")),
            )
        ],
    )

    traffic_script = os.path.join(bringup_pkg, "scripts", "spawn_traffic.py")

    # Built at launch time so the scalar traffic args can take the town's
    # override from carla_scene_params.yaml (_scene_arg).
    def _traffic_spawner(context):
        def scene(key):
            return _scene_arg(context, bringup_defaults, key)

        return [
            ExecuteProcess(
                cmd=[
                    "python3", "-u", traffic_script,
                    "--host", LaunchConfiguration("carla_host"),
                    "--port", LaunchConfiguration("carla_port"),
                    "--role-name", LaunchConfiguration("ego_role_name"),
                    "--count", scene("traffic_count"),
                    "--moving-fraction", scene("traffic_moving_fraction"),
                    "--speed-kmh", scene("traffic_speed_kmh"),
                    "--fast-fraction", scene("traffic_fast_fraction"),
                    "--fast-factor", scene("traffic_fast_factor"),
                    "--slow-fraction", scene("traffic_slow_fraction"),
                    "--slow-factor", scene("traffic_slow_factor"),
                    "--radius", scene("traffic_radius"),
                    "--relocate-min-ego-gap",
                    scene("traffic_relocate_min_ego_gap"),
                    "--seed", scene("traffic_seed"),
                    "--vehicle-mix",
                    LaunchConfiguration("traffic_vehicle_mix"),
                    "--middle-lanes-only", scene("traffic_middle_lanes_only"),
                    "--parked-vehicle-mix",
                    LaunchConfiguration("traffic_parked_vehicle_mix"),
                ],
                output="screen",
                additional_env={
                    "PYTHONNOUSERSITE": "1",
                    "PYTHONPATH": carla_pythonpath,
                },
                condition=IfCondition(LaunchConfiguration("spawn_traffic")),
            )
        ]

    traffic_process = TimerAction(
        period=10.0,
        actions=[OpaqueFunction(function=_traffic_spawner)],
    )

    cleanup_guard_process = ExecuteProcess(
        cmd=[
            "python3",
            "-u",
            cleanup_scenario_script,
            "--host",
            LaunchConfiguration("carla_host"),
            "--port",
            LaunchConfiguration("carla_port"),
            "--timeout",
            LaunchConfiguration("carla_timeout"),
            "--ego-role-name",
            LaunchConfiguration("ego_role_name"),
            "--sensor-role-names",
            LaunchConfiguration("scenario_sensor_role_names"),
            "--settle-seconds",
            "0.5",
            "--wait-for-signal",
        ],
        output="screen",
        additional_env={
            "PYTHONNOUSERSITE": "1",
            "PYTHONPATH": carla_pythonpath,
        },
        condition=IfCondition(
            LaunchConfiguration("cleanup_stale_scenario_actors")
        ),
    )

    spectator_follow_process = TimerAction(
        period=6.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "python3",
                    "-u",
                    spectator_follow_script,
                    "--host", LaunchConfiguration("carla_host"),
                    "--port", LaunchConfiguration("carla_port"),
                    "--timeout", LaunchConfiguration("carla_timeout"),
                    "--role-name", LaunchConfiguration("ego_role_name"),
                    "--distance", LaunchConfiguration("spectator_follow_distance"),
                    "--height", LaunchConfiguration("spectator_follow_height"),
                    "--pitch", LaunchConfiguration("spectator_follow_pitch"),
                    "--yaw-offset", LaunchConfiguration("spectator_follow_yaw_offset"),
                    "--hz", LaunchConfiguration("spectator_follow_hz"),
                ],
                output="screen",
                additional_env={
                    "PYTHONNOUSERSITE": "1",
                    "PYTHONPATH": carla_pythonpath,
                },
                condition=IfCondition(LaunchConfiguration("follow_spectator")),
            )
        ],
    )

    # ── Static TF (map → world) ───────────────────────────────────────────────
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_map_world",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--yaw", "0", "--pitch", "0", "--roll", "0",
            "--frame-id", "map", "--child-frame-id", "world",
        ],
        parameters=[{"use_sim_time": True}],
    )

    # ── RViz2 ─────────────────────────────────────────────────────────────────
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", PathJoinSubstitution(
            [os.path.join(bringup_pkg, "rviz"),
             LaunchConfiguration("rviz_config")])],
        parameters=[{"use_sim_time": True}],
    )

    spawn_action = TimerAction(
        period=4.0,
        actions=[spawn_node],
    )

    return LaunchDescription(args + [
        LogInfo(msg="[SNU-TAXI-AD-CARLA] 런치 시작..."),
        SetEnvironmentVariable("PYTHONNOUSERSITE", "1"),
        OpaqueFunction(function=_preflight_planner),
        OpaqueFunction(function=_preflight_bridge),
        OpaqueFunction(function=_preflight_control_chain),
        OpaqueFunction(function=_prepare_spawn_config),
        cleanup_guard_process,
        static_tf_node,
        carla_bridge_node,
        spawn_action,
        parked_vehicle_process,
        viz_veh_process,
        traffic_process,
        spectator_follow_process,
        OpaqueFunction(function=_create_planner_action),
        rviz_node,
    ])
