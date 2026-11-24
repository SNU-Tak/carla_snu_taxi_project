"""Whole-inventory consistency checks for sensor profiles.

No hardcoded per-profile expectations: every YAML under config/sensor_profiles
is enumerated automatically, so a malformed profile fails this test at change
time instead of at someone's launch.
"""

from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
SENSOR_PROFILE_DIR = ROOT / "config" / "sensor_profiles"
SENSOR_PROFILES = sorted(SENSOR_PROFILE_DIR.glob("*.yaml"))
LAUNCH_PATH = ROOT / "launch" / "snu_taxi_ad_carla.launch.py"


def _load(path):
    return yaml.safe_load(path.read_text())


def test_profile_inventory_is_not_empty():
    # Guard against the glob silently matching nothing (e.g. after a move).
    assert SENSOR_PROFILES


@pytest.mark.parametrize("path", SENSOR_PROFILES, ids=lambda p: p.stem)
def test_sensor_profile_schema(path):
    profile = _load(path)
    # name-based resolution assumes name == filename
    assert str(profile.get("name", "")).strip() == path.stem
    sensors = profile.get("sensors")
    assert isinstance(sensors, list) and sensors
    ids = [str(sensor.get("id", "")) for sensor in sensors]
    assert all(ids), f"empty sensor id in {path.name}"
    assert len(ids) == len(set(ids)), f"duplicate sensor ids in {path.name}"


def test_launch_default_sensor_profile_exists():
    """The one sensor profile _load_sensor_profile loads must exist."""
    assert '_SENSOR_PROFILE = "zoox_ot128_2_qt128_2_realtime.yaml"' in LAUNCH_PATH.read_text()
    assert (SENSOR_PROFILE_DIR / "zoox_ot128_2_qt128_2_realtime.yaml").is_file()
