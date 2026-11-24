"""Unit tests for snu_taxi_ad_carla.launch.py helper logic.

Synthetic fixtures only — profile YAML contents are covered by
test_profile_consistency.py, which enumerates the config inventory instead
of hardcoding per-profile expectations.
"""

import copy
import importlib.util
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = ROOT / "launch" / "snu_taxi_ad_carla.launch.py"

SPEC = importlib.util.spec_from_file_location("snu_taxi_ad_carla_launch", LAUNCH_PATH)
LAUNCH_MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH_MODULE)


def _declared_default(name):
    launch_description = LAUNCH_MODULE.generate_launch_description()
    argument = next(
        entity
        for entity in launch_description.entities
        if getattr(entity, "name", None) == name
    )
    return "".join(value.perform(None) for value in argument.default_value)


def test_defaults_drive_the_zoox_on_the_snu_map():
    """A bare `ros2 launch` must match what run_snu_taxi.sh starts.

    run_snu_taxi.sh is a thin wrapper that only forwards launch arguments;
    if these defaults drift apart, the two entry points quietly launch
    different vehicles. Term-project defaults: zoox on snu_eng_upper, GT
    pose and GT objects, no parked-vehicle scene.
    """
    assert _declared_default("vehicle_filter") == "vehicle.snu.zoox"
    assert _declared_default("spawn_parked_vehicles") == "false"
    assert _declared_default("town") == "snu_eng_upper"
    assert (_declared_default("goal_x"), _declared_default("goal_y")) == (
        "-48.0", "554.0")
    assert (
        _declared_default("camera_image_size_x_override"),
        _declared_default("camera_image_size_y_override"),
    ) == ("640", "360")


def test_perception_is_ground_truth_only():
    """Perception is the CARLA GT relay only: no launch argument selects a
    learned detector or a tracker (names of the removed options)."""
    names = {
        entity.name for entity in LAUNCH_MODULE.generate_launch_description().entities
        if entity.__class__.__name__ == "DeclareLaunchArgument"
    }
    gone = {"tracker", "detection_backend", "bevfusion_enabled", "perception_profile",
            "bevfusion_checkpoint", "mmdet3d_root"}
    assert not names & gone
    text = LAUNCH_PATH.read_text()
    assert "snu_taxi_object_tracking" not in text and "bevfusion_perception" not in text


def test_camera_overrides_do_not_modify_lidar_settings():
    sensors = [
        {
            "id": "front_camera",
            "type": "sensor.camera.rgb",
            "image_size_x": 960,
            "image_size_y": 540,
            "sensor_tick": 0.2,
        },
        {
            "id": "front_lidar",
            "type": "sensor.lidar.ray_cast",
            "sensor_tick": 0.1,
            "points_per_second": 1_000_000,
        },
    ]

    LAUNCH_MODULE._apply_camera_overrides(sensors, "640", "360", "0.25")

    assert sensors[0]["image_size_x"] == 640
    assert sensors[0]["image_size_y"] == 360
    assert sensors[0]["sensor_tick"] == pytest.approx(0.25)
    assert sensors[1] == {
        "id": "front_lidar",
        "type": "sensor.lidar.ray_cast",
        "sensor_tick": 0.1,
        "points_per_second": 1_000_000,
    }


@pytest.mark.parametrize(
    ("width", "height", "sensor_tick"),
    [("0", "", ""), ("", "-1", ""), ("", "", "0")],
)
def test_camera_overrides_reject_non_positive_values(width, height, sensor_tick):
    with pytest.raises(RuntimeError, match="must be positive"):
        LAUNCH_MODULE._apply_camera_overrides(
            [{"type": "sensor.camera.rgb"}], width, height, sensor_tick
        )


@pytest.mark.parametrize(
    ("role_name", "expected"),
    [
        ("ego_vehicle", True),
        ("parked_global_r12_1", True),
        ("hero", False),
        ("autopilot", False),
        ("", False),
    ],
)
def test_stale_scenario_actor_role_filter(role_name, expected):
    assert LAUNCH_MODULE._is_stale_scenario_role(role_name, "ego_vehicle") is expected


@pytest.mark.parametrize(
    ("actor_type", "role_name", "has_parent", "expected"),
    [
        ("sensor.other.imu", "imu", False, True),
        ("sensor.camera.rgb", "front_camera", False, True),
        ("sensor.lidar.ray_cast", "front_ot128", True, False),
        ("sensor.other.imu", "unrelated_imu", False, False),
        ("vehicle.snu.zoox", "ego_vehicle", False, False),
    ],
)
def test_stale_orphan_sensor_filter(actor_type, role_name, has_parent, expected):
    sensor_roles = {"imu", "front_camera", "front_ot128"}
    assert LAUNCH_MODULE._is_stale_orphan_sensor(
        actor_type, role_name, has_parent, sensor_roles
    ) is expected


def test_bridge_guard_matches_server_even_across_ros_domains(tmp_path):
    params = tmp_path / "params.yaml"
    params.write_text('/**:\n  ros__parameters:\n    host: 127.0.0.1\n    port: 2000\n')
    proc = tmp_path / "1234"
    proc.mkdir()
    (proc / "cmdline").write_bytes(
        f'/usr/bin/python3\0/install/carla_ros_bridge/lib/carla_ros_bridge/bridge\0'
        f'--ros-args\0--params-file\0{params}\0'.encode())
    assert LAUNCH_MODULE._existing_bridge_pids("localhost", 2000, tmp_path) == [1234]
    assert LAUNCH_MODULE._existing_bridge_pids("localhost", 2001, tmp_path) == []
    (proc / "cmdline").write_bytes(b'/usr/bin/python3\0some_unrelated_script.py\0')
    assert LAUNCH_MODULE._existing_bridge_pids("localhost", 2000, tmp_path) == []


# ── offline map folder ──────────────────────────────────────────────────────

def _map_context(tmp_path, monkeypatch, **configs):
    from launch import LaunchContext

    # Map folders live in the snu_taxi_offline_map package's assets/.
    share = tmp_path / "install" / "snu_taxi_offline_map" / "share" / "snu_taxi_offline_map"
    share.mkdir(parents=True, exist_ok=True)
    monkeypatch.setattr(
        LAUNCH_MODULE, "get_package_share_directory", lambda _: str(share))
    context = LaunchContext()
    context.launch_configurations.update(
        {"map_dir": "", "town": "snu_eng_upper", **configs})
    return context


def _maps_root(tmp_path):
    return tmp_path / "install" / "snu_taxi_offline_map" / "share" / "snu_taxi_offline_map" / "assets"


def test_map_dir_defaults_to_the_town_folder():
    # empty = the town's folder in _TOWN_MAP_DIRS
    assert _declared_default("map_dir") == ""


@pytest.mark.parametrize("town", sorted(LAUNCH_MODULE._TOWN_MAP_DIRS))
def test_map_dir_follows_the_town_under_offline_map_assets(tmp_path, monkeypatch, town):
    context = _map_context(tmp_path, monkeypatch, town=town)
    folder = _maps_root(tmp_path) / LAUNCH_MODULE._TOWN_MAP_DIRS[town]
    with pytest.raises(RuntimeError, match="snu_taxi_offline_map/assets"):
        LAUNCH_MODULE._map_dir(context)  # not installed yet
    folder.mkdir(parents=True)
    assert LAUNCH_MODULE._map_dir(context) == str(folder)


def test_shipped_town_maps_exist_in_the_source_assets():
    assets = (Path(__file__).resolve().parents[4] / "snu_taxi_offline_route"
              / "snu_taxi_offline_map" / "assets")
    for town, folder in LAUNCH_MODULE._TOWN_MAP_DIRS.items():
        assert (assets / folder / "lanes" / "graph.yaml").is_file(), town


def test_map_dir_override(tmp_path, monkeypatch):
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    context = _map_context(tmp_path, monkeypatch, map_dir=str(elsewhere))
    assert LAUNCH_MODULE._map_dir(context) == str(elsewhere)
    # a bare name is a folder under snu_taxi_offline_map/assets
    (_maps_root(tmp_path) / "other_build").mkdir(parents=True)
    context = _map_context(tmp_path, monkeypatch, map_dir="other_build")
    assert LAUNCH_MODULE._map_dir(context) == str(
        _maps_root(tmp_path) / "other_build")


def test_map_dir_is_empty_for_a_town_without_a_folder(tmp_path, monkeypatch):
    # never another map's data
    context = _map_context(tmp_path, monkeypatch, town="Town01")
    assert LAUNCH_MODULE._map_dir(context) == ""


# ── control chain ─────────────────────────────────────────────────────────────

CHAIN_PARAMS_PATH = ROOT / "config" / "control_chain_params.yaml"
# Keys the launch injects after control_chain_params.yaml (vehicle values).
INJECTED_KEYS = {
    "use_sim_time", "ego_role_name", "wheelbase",
    "delta_f_max_deg", "delta_r_max_deg", "a_max", "v_max",
    "control_accel_deadband", "control_throttle_max",
    "control_brake_max", "control_brake_deadband",
    "control_stop_hold_brake",
}
CHAIN_NODE_SOURCES = {
    "lower_controller":
        ROOT.parent / "snu_taxi_lower_controller" / "src" / "lower_legacy_node.cpp",
    "carla_control_adapter":
        ROOT.parent / "snu_taxi_lower_controller" / "src" / "carla_control_adapter_node.cpp",
}
REMOVED_ARGUMENTS = (
    # removed planner and control-chain options
    "mode_override", "constant_speed_mode_override", "load_transfer_override",
    "object_box_shrink_override", "vehicle_a_max_override",
    "route_boundary_obstacles_override", "control_timer_sim_time_override",
    "control_hz_override", "planner_use_tracked_objects", "dock_enable",
    "control_mode", "upper_controller", "external_path_model", "external_ref_fix",
    # vehicle writers past the chain (2026-11-20)
    "velocity_control", "use_manual_control", "parked_vehicle_positions_file",
    # PIL rolling-plot images (their input topics had no publisher)
    "steering_angle_plot_image",
    # removed options (2026-11-24): one fixed sensor profile, no LiDAR tuning,
    # always a synchronous bridge and a spawned ego, rear steering always on
    # (actuation assumes counter-phase 4WS), plain one-pass waypoint driving
    "sensor_profile", "lidar_range_override", "lidar_total_points_per_second_override",
    "disable_rear_steer", "bridge_synchronous_mode", "spawn_vehicle",
    "lap_loop", "lap_wait_for_start",
)


def _control_context(**configs):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update({"lower_controller": "legacy", **configs})
    return context


def _vehicle_section():
    import yaml

    params = yaml.safe_load((ROOT / "config" / "snu_taxi_ad_params.yaml").read_text())
    return params[LAUNCH_MODULE._VEHICLE_SECTION]["ros__parameters"]


def test_defaults_drive_the_sampling_planner_through_the_chain():
    assert _declared_default("planner") == "sampling"
    assert _declared_default("lower_controller") == "legacy"
    assert _declared_default("control_log_level") == ""
    assert LAUNCH_MODULE._PLANNERS == ("sampling", "rl")


@pytest.mark.parametrize("name", REMOVED_ARGUMENTS)
def test_removed_arguments_are_gone(name):
    from launch.actions import DeclareLaunchArgument

    declared = {
        entity.name for entity in LAUNCH_MODULE.generate_launch_description().entities
        if isinstance(entity, DeclareLaunchArgument)}
    assert name not in declared


@pytest.mark.parametrize("planner", ["baseline", "sampler", ""])
def test_unknown_planner_is_rejected(planner):
    with pytest.raises(RuntimeError, match="planner"):
        LAUNCH_MODULE._resolve_planner(_control_context(planner=planner))


def test_lower_controller_choice_is_strict_and_normalised():
    assert LAUNCH_MODULE._resolve_control_options(
        _control_context(lower_controller=" NONE ")) == {"lower_controller": "none"}
    with pytest.raises(RuntimeError, match="lower_controller"):
        LAUNCH_MODULE._resolve_control_options(_control_context(lower_controller="pid"))


@pytest.mark.parametrize(
    ("lower", "expected"),
    [
        ("legacy", [
            ("carla_control_adapter", "snu_taxi_lower_controller", "carla_control_adapter"),
            ("actuation", "snu_taxi_actuation", "actuation_node"),
            ("lower_controller", "snu_taxi_lower_controller", "lower_legacy"),
        ]),
        ("none", [
            ("carla_control_adapter", "snu_taxi_lower_controller", "carla_control_adapter"),
            ("actuation", "snu_taxi_actuation", "actuation_node"),
        ]),
    ],
)
def test_chain_nodes_follow_the_lower_controller_choice(lower, expected):
    options = LAUNCH_MODULE._resolve_control_options(_control_context(lower_controller=lower))
    nodes = LAUNCH_MODULE._requested_chain_nodes(options)
    assert [(n["name"], n["package"], n["executable"]) for n in nodes] == expected


def test_module_loggers_cover_the_control_chain():
    options = LAUNCH_MODULE._resolve_control_options(_control_context())
    names = {n["name"] for n in LAUNCH_MODULE._requested_chain_nodes(options)}
    assert names == set(LAUNCH_MODULE.MODULE_LOGGERS["control"])


def test_shared_node_parameters_come_from_the_chain_values():
    common = {"ego_role_name": "ego_vehicle", "wheelbase": 2.5, "delta_f_max_deg": 30.0,
              "v_max": 3.1, "a_max": 8.0}
    act = LAUNCH_MODULE._shared_node_parameters("actuation", common)
    assert act == {"use_sim_time": True, "ego_role_name": "ego_vehicle", "wheelbase": 2.5,
                   "delta_max_deg": 30.0, "v_max": 3.1, "a_max": 8.0,
                   "speed_kp": 0.0, "speed_ki": 0.0, "speed_cap": 0.0}
    act = LAUNCH_MODULE._shared_node_parameters("actuation", common, (1.0, 0.5))
    assert (act["speed_kp"], act["speed_ki"]) == (1.0, 0.5)


def test_common_parameters_mirror_the_vehicle_section():
    # as the launch does: the vehicle section plus the pedal map table (control_* keys)
    vehicle = {**_vehicle_section(),
               **LAUNCH_MODULE._pedal_map_parameters(str(ROOT / "config"), "pedal_map_zoox.yaml")}
    common = LAUNCH_MODULE._chain_common_parameters(vehicle, "ego_vehicle")
    assert set(common) == INJECTED_KEYS | set(LAUNCH_MODULE._PEDAL_MAP_TABLE_KEYS)
    assert common["use_sim_time"] is True and common["ego_role_name"] == "ego_vehicle"
    for key, vkey in (("wheelbase", "vehicle_wheelbase"),
                      ("delta_f_max_deg", "vehicle_delta_f_max_deg"),
                      ("delta_r_max_deg", "vehicle_delta_r_max_deg"),
                      ("v_max", "vehicle_v_max")):
        assert common[key] == pytest.approx(vehicle[vkey]), key
    for key in LAUNCH_MODULE._PEDAL_MAP_SCALAR_KEYS:
        assert common[key] == pytest.approx(vehicle[key]), key
    assert common["a_max"] == pytest.approx(LAUNCH_MODULE._SHARED_A_MAX)
    # a node that declares a double rejects an int override
    for key, value in common.items():
        if key in LAUNCH_MODULE._PEDAL_MAP_TABLE_KEYS:
            assert all(isinstance(x, float) for x in value), key
        elif key not in ("use_sim_time", "ego_role_name"):
            assert isinstance(value, float), key


def test_common_parameters_clamp_and_type_the_values():
    common = LAUNCH_MODULE._chain_common_parameters(
        {"vehicle_wheelbase": 7, "vehicle_delta_r_max_deg": 0,
         "vehicle_delta_f_max_deg": 120, "control_throttle_max": 1.7,
         "control_brake_max": -0.2, "vehicle_v_max": 8.33}, "hero")
    assert common["wheelbase"] == 7.0 and isinstance(common["wheelbase"], float)
    assert common["delta_f_max_deg"] == 89.0
    assert common["control_throttle_max"] == 1.0 and common["control_brake_max"] == 0.0
    assert common["v_max"] == pytest.approx(8.33) and common["ego_role_name"] == "hero"


def test_pedal_map_default_is_zoox_and_loads():
    assert _declared_default("pedal_map") == "pedal_map_zoox.yaml"
    pm = LAUNCH_MODULE._pedal_map_parameters(str(ROOT / "config"), "pedal_map_zoox.yaml")
    absolute = LAUNCH_MODULE._pedal_map_parameters(
        "/nonexistent", str(ROOT / "config" / "pedal_map_zoox.yaml"))
    assert absolute == pm
    speeds = pm["control_pedal_map_speeds"]
    thr, brk = pm["control_pedal_map_throttle"], pm["control_pedal_map_brake"]
    assert thr[0] == 0.0     # first column = coast
    for i, v in enumerate(speeds):
        row = pm["control_pedal_map_throttle_accel"][i * len(thr):(i + 1) * len(thr)]
        brow = pm["control_pedal_map_brake_accel"][i * len(brk):(i + 1) * len(brk)]
        assert all(b > a for a, b in zip(row, row[1:])), v
        assert all(b < a for a, b in zip(brow, brow[1:])), v
        # step 2.5 target: +2.0 m/s^2 within the throttle cap up to 6 m/s
        if v <= 6.0:
            assert row[thr.index(pm["control_throttle_max"])] >= 2.0, v
    assert all(isinstance(x, float) for k in LAUNCH_MODULE._PEDAL_MAP_TABLE_KEYS
               for x in pm[k])


def test_pedal_map_rejects_unknown_name_and_bad_tables(tmp_path):
    with pytest.raises(RuntimeError, match="no such table file"):
        LAUNCH_MODULE._pedal_map_parameters(str(ROOT / "config"), "pedal_map_missing.yaml")
    import yaml
    good = yaml.safe_load((ROOT / "config" / "pedal_map_zoox.yaml").read_text())
    bad = copy.deepcopy(good)
    bad["pedal_map"]["control_pedal_map_brake_accel"].pop()
    (tmp_path / "pedal_map_bad.yaml").write_text(yaml.safe_dump(bad))
    with pytest.raises(RuntimeError, match="expected"):
        LAUNCH_MODULE._pedal_map_parameters(str(tmp_path), "pedal_map_bad.yaml")


def test_vehicle_section_leaves_the_pedal_map_to_the_pedal_map_file():
    keys = LAUNCH_MODULE._PEDAL_MAP_TABLE_KEYS + LAUNCH_MODULE._PEDAL_MAP_SCALAR_KEYS
    assert not [k for k in keys if k in _vehicle_section()]


def test_params_file_has_no_planner_section():
    """Only the vehicle section remains: the GT perception nodes take
    everything from the launch."""
    import yaml

    params = yaml.safe_load((ROOT / "config" / "snu_taxi_ad_params.yaml").read_text())
    assert "snu_taxi_baseline_planner" not in params
    assert set(params) == {LAUNCH_MODULE._VEHICLE_SECTION}


def test_cruise_speed_overrides_from_v_nom_and_v_max_args():
    yaml = {"vehicle_v_nom": 5.56, "vehicle_v_max": 8.33}
    cruise = LAUNCH_MODULE._cruise_speed_overrides
    assert cruise(None, None, yaml) == {}
    # v_nom alone: v_max keeps the yaml ratio
    assert cruise(4.0, None, yaml) == pytest.approx(
        {"vehicle_v_nom": 4.0, "vehicle_v_max": 4.0 * 8.33 / 5.56})
    # v_max given: the cap is set on its own
    assert cruise(5.56, 8.33, yaml) == {"vehicle_v_nom": 5.56, "vehicle_v_max": 8.33}
    assert cruise(None, 10.0, yaml) == {"vehicle_v_max": 10.0}
    with pytest.raises(RuntimeError, match="v_max"):
        cruise(5.56, 5.0, yaml)
    with pytest.raises(RuntimeError, match="v_max"):
        cruise(None, 2.0, yaml)


def test_chain_params_file_leaves_shared_values_to_the_launch():
    """The launch overrides INJECTED_KEYS after this file, so a value written
    here would be silently ignored — keep them out of it altogether."""
    import yaml

    data = yaml.safe_load(CHAIN_PARAMS_PATH.read_text())
    # lower_controller takes every tunable from the launch: no section
    assert set(data) == {"carla_control_adapter"}
    for section, body in data.items():
        params = body["ros__parameters"]
        assert params, section
        leaked = INJECTED_KEYS & set(params)
        assert not leaked, f"{section} sets launch-injected keys {leaked}"
        for key, value in params.items():
            # double parameters reject integer overrides at node start
            assert isinstance(value, (float, bool, str)), (section, key, value)


def _undeclared(source, keys):
    """Keys that never appear quoted in a node's C++ source (= not declared)."""
    import re

    if not source.is_file():
        pytest.skip(f"{source} is not in this checkout")
    text = source.read_text()
    return [key for key in keys
            if key != "use_sim_time"
            and not re.search(r"""["']%s["']""" % re.escape(key), text)]


def test_chain_params_file_only_sets_declared_parameters():
    """A key the node never declares is silently ignored by ROS — catch typos
    and renames (the file is the tuning surface the docs point at)."""
    import yaml

    data = yaml.safe_load(CHAIN_PARAMS_PATH.read_text())
    for section, body in data.items():
        source = CHAIN_NODE_SOURCES[section]
        undeclared = _undeclared(source, body["ros__parameters"])
        assert not undeclared, f"{source.name} declares none of {undeclared}"


@pytest.mark.parametrize("node", sorted(CHAIN_NODE_SOURCES))
def test_chain_node_parameters_are_all_declared(node):
    """The launch passes each C++ chain node only keys it declares."""
    vehicle = {**_vehicle_section(),
               **LAUNCH_MODULE._pedal_map_parameters(str(ROOT / "config"), "pedal_map_zoox.yaml")}
    common = LAUNCH_MODULE._chain_common_parameters(vehicle, "ego_vehicle")
    common["speed_cap"] = 7.0      # speed_cap_mps:= adds this for actuation only
    params = LAUNCH_MODULE._chain_node_parameters(node, common)
    assert set(params) == {"use_sim_time", "ego_role_name"} | set(
        LAUNCH_MODULE._CHAIN_NODE_KEYS[node])
    undeclared = _undeclared(CHAIN_NODE_SOURCES[node], params)
    assert not undeclared, f"{node} would ignore {undeclared}"


def test_chain_node_parameters_put_the_vehicle_values_last():
    from launch import LaunchContext
    from launch_ros.parameter_descriptions import ParameterFile

    options = LAUNCH_MODULE._resolve_control_options(_control_context())
    common = {"use_sim_time": True, "ego_role_name": "ego_vehicle", "wheelbase": 2.5,
              "delta_f_max_deg": 30.0, "v_max": 8.33, "a_max": 8.0}
    nodes = LAUNCH_MODULE._control_chain_nodes(
        options, str(CHAIN_PARAMS_PATH), common, ["--log-level", "info"])
    assert [node.node_executable for node in nodes] == [
        "carla_control_adapter", "actuation_node", "lower_legacy"]
    for node in nodes:
        parameters = node._Node__parameters
        if node.node_executable == "actuation_node":
            assert len(parameters) == 1 and isinstance(parameters[0], dict)
            continue
        assert len(parameters) == 2
        assert isinstance(parameters[0], ParameterFile)
        assert str(parameters[0].evaluate(LaunchContext())) == str(CHAIN_PARAMS_PATH)
        assert isinstance(parameters[1], dict)  # later entry wins over the file


def test_missing_controller_package_fails_before_launching(tmp_path, monkeypatch):
    from ament_index_python.packages import PackageNotFoundError

    def fake_prefix(package):
        if package == "snu_taxi_lower_controller":
            raise PackageNotFoundError(package)
        return str(tmp_path / package)

    monkeypatch.setattr(LAUNCH_MODULE, "get_package_prefix", fake_prefix)
    with pytest.raises(RuntimeError, match="lower_controller:=none"):
        LAUNCH_MODULE._check_node_executable(
            "snu_taxi_lower_controller", "lower_legacy", "lower_controller:=legacy",
            ", or pass lower_controller:=none and run your own node")
    with pytest.raises(RuntimeError, match="Missing executable"):
        LAUNCH_MODULE._check_node_executable(
            "snu_taxi_actuation", "actuation_node", "the control chain")
    executable = tmp_path / "snu_taxi_actuation" / "lib" / "snu_taxi_actuation" / "actuation_node"
    executable.parent.mkdir(parents=True)
    executable.write_text("#!/bin/sh\n")
    executable.chmod(0o755)
    LAUNCH_MODULE._check_node_executable("snu_taxi_actuation", "actuation_node", "the control chain")


def test_chain_preflight_checks_only_the_requested_nodes(tmp_path, monkeypatch):
    looked_up = []

    def fake_prefix(package):
        looked_up.append(package)
        return str(tmp_path / package)

    for package, executable in (
        ("snu_taxi_lower_controller", "carla_control_adapter"),
        ("snu_taxi_actuation", "actuation_node"),
    ):
        path = tmp_path / package / "lib" / package / executable
        path.parent.mkdir(parents=True)
        path.write_text("#!/bin/sh\n")
        path.chmod(0o755)
    monkeypatch.setattr(LAUNCH_MODULE, "get_package_prefix", fake_prefix)
    monkeypatch.setattr(LAUNCH_MODULE, "_control_params_file", lambda: str(CHAIN_PARAMS_PATH))
    assert LAUNCH_MODULE._preflight_control_chain(_control_context(lower_controller="none")) == []
    assert sorted(looked_up) == ["snu_taxi_actuation", "snu_taxi_lower_controller"]


def test_no_process_drives_the_vehicle_past_ros():
    """The adapter stays the only vehicle writer: no helper process sends CARLA
    vehicle commands."""
    from launch.actions import ExecuteProcess, TimerAction

    launch_description = LAUNCH_MODULE.generate_launch_description()
    commands = [
        "".join("".join(getattr(sub, "text", "") for sub in part) for part in action.cmd)
        for entity in launch_description.entities
        if isinstance(entity, TimerAction)
        for action in entity.actions
        if isinstance(action, ExecuteProcess)
    ]
    assert commands  # the other helper processes are still found
    assert not any("ideal_velocity_actuator" in cmd for cmd in commands)


def test_bridge_is_synchronous_and_the_ego_always_spawns():
    from launch.actions import TimerAction
    from launch_ros.actions import Node

    launch_description = LAUNCH_MODULE.generate_launch_description()
    bridge = next(entity for entity in launch_description.entities
                  if isinstance(entity, Node) and entity.node_package == "carla_ros_bridge")
    parameters = {"".join(part.text for part in key): value
                  for key, value in bridge._Node__parameters[0].items()}
    assert parameters["synchronous_mode"] is True
    spawners = [action for entity in launch_description.entities
                if isinstance(entity, TimerAction) for action in entity.actions
                if isinstance(action, Node) and action.node_package == "carla_spawn_objects"]
    assert len(spawners) == 1 and spawners[0].condition is None


def test_ego_config_leaves_the_vehicle_to_the_adapter():
    """No actor.pseudo.control (a second vehicle write path) and no unused
    /carla/markers pseudo sensor; the launch writes the spawn point."""
    import json

    config = json.loads((ROOT / "config" / "ego_vehicle.json").read_text())
    types = {obj["type"] for obj in config["objects"]}
    types |= {sensor["type"] for obj in config["objects"] for sensor in obj.get("sensors", [])}
    assert "actor.pseudo.control" not in types and "sensor.pseudo.markers" not in types
    ego = next(obj for obj in config["objects"] if obj["type"].startswith("vehicle."))
    assert "spawn_point" not in ego


def _default_context(**overrides):
    """Every declared launch argument at its default, then the overrides."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    context = LaunchContext()
    for entity in LAUNCH_MODULE.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = "".join(
                value.perform(context) for value in entity.default_value)
    context.launch_configurations.update(overrides)
    return context


@pytest.mark.parametrize("v_nom", ["", "4.0"])
def test_create_planner_action_starts_the_sampling_planner_and_the_chain(v_nom, monkeypatch):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    from launch.actions import TimerAction
    from launch_ros.utilities import evaluate_parameters

    for package in ("snu_taxi_offline_map", "snu_taxi_perception"):
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            pytest.skip(f"{package} is not installed")
    monkeypatch.setattr(LAUNCH_MODULE, "_control_params_file", lambda: str(CHAIN_PARAMS_PATH))
    context = _default_context(v_nom=v_nom)
    actions = LAUNCH_MODULE._create_planner_action(context)
    # GT perception: the object relay runs, no tracker
    names = [getattr(a, "node_executable", None) for a in actions]
    assert "object_detection_node" in names
    assert not {"tracking_node", "object_tracking_node"} & set(names)
    timers = [a for a in actions
              if isinstance(a, TimerAction)
              and any(getattr(n, "node_executable", None) == "sampling_planner_node"
                      for n in a.actions)]
    assert len(timers) == 1
    planner, *chain = timers[0].actions

    def params(node):
        out = {}
        for entry in evaluate_parameters(context, node._Node__parameters):
            if isinstance(entry, dict):
                out.update(entry)
        return out

    vehicle = _vehicle_section()
    expected_v_nom = float(v_nom) if v_nom else vehicle["vehicle_v_nom"]
    assert params(planner)["v_nom"] == pytest.approx(expected_v_nom)
    assert params(planner)["map_dir"].endswith("snu_upper_eng_v1")
    assert [n._Node__node_name for n in chain] == [
        "carla_control_adapter", "actuation", "lower_controller"]
    for node in chain:
        values = params(node)
        assert values["use_sim_time"] is True and values["ego_role_name"] == "ego_vehicle"
    adapter, actuation, lower = (params(n) for n in chain)
    assert actuation["wheelbase"] == pytest.approx(vehicle["vehicle_wheelbase"])
    assert actuation["a_max"] == pytest.approx(8.0) and lower["a_max"] == pytest.approx(8.0)
    assert adapter["delta_f_max_deg"] == pytest.approx(vehicle["vehicle_delta_f_max_deg"])
    assert "wheelbase" not in adapter and "wheelbase" not in lower
    assert lower["control_pedal_map_speeds"]
    expected_v_max = (expected_v_nom * vehicle["vehicle_v_max"] / vehicle["vehicle_v_nom"])
    assert actuation["v_max"] == pytest.approx(expected_v_max)
    assert adapter["v_max"] == pytest.approx(expected_v_max)


def test_chain_preflight_runs_before_carla_is_touched():
    """Validation must precede _prepare_spawn_config (stale-actor cleanup)."""
    from launch.actions import OpaqueFunction

    launch_description = LAUNCH_MODULE.generate_launch_description()
    order = [
        entity._OpaqueFunction__function.__name__
        for entity in launch_description.entities
        if isinstance(entity, OpaqueFunction)
    ]
    assert order.index("_preflight_control_chain") < order.index("_prepare_spawn_config")
    assert order.index("_preflight_planner") < order.index("_prepare_spawn_config")


# ── per-town traffic overrides ──────────────────────────────────────────────

def _scene_context(**configs):
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        {"town": "OtherTown", "traffic_count": "30",
         "traffic_middle_lanes_only": "true", **configs})
    return context


_SCENE = {
    "traffic_count": 30,
    "traffic_middle_lanes_only": True,
    "traffic_town_overrides": {
        "OtherTown": {"traffic_count": 9, "traffic_middle_lanes_only": False}},
}


def test_town_override_replaces_a_default_left_alone():
    context = _scene_context()
    assert LAUNCH_MODULE._scene_arg(context, _SCENE, "traffic_count") == "9"
    assert LAUNCH_MODULE._scene_arg(
        context, _SCENE, "traffic_middle_lanes_only") == "false"


def test_cli_value_beats_the_town_override():
    context = _scene_context(traffic_count="5")
    assert LAUNCH_MODULE._scene_arg(context, _SCENE, "traffic_count") == "5"


def test_other_towns_keep_the_base_value():
    context = _scene_context(town="ThirdTown")
    assert LAUNCH_MODULE._scene_arg(context, _SCENE, "traffic_count") == "30"


def test_actuation_speed_pi_is_off_by_default():
    assert _declared_default("actuation_speed_kp") == "0.0"
    assert _declared_default("actuation_speed_ki") == "0.0"
    ctx = _control_context(actuation_speed_kp="0.0", actuation_speed_ki="0.0")
    assert LAUNCH_MODULE._actuation_speed_pi(ctx) == (0.0, 0.0)
    ctx = _control_context(actuation_speed_kp="1.0", actuation_speed_ki="0.5")
    assert LAUNCH_MODULE._actuation_speed_pi(ctx) == (1.0, 0.5)
    with pytest.raises(RuntimeError, match=">= 0"):
        LAUNCH_MODULE._actuation_speed_pi(_control_context(
            actuation_speed_kp="-1", actuation_speed_ki="0"))
