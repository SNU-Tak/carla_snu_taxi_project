#!/usr/bin/env zsh

emulate -L zsh
setopt null_glob

# Resolve the workspace root from this script location:
#   <workspace>/src/carla_snu_taxi_project/scripts/build_workspace.sh
WS_DIR="$(cd "${0:A:h}/../../.." && pwd)"
echo "=================================================="
echo " SNU Taxi workspace build"
echo " path: $WS_DIR"
echo "=================================================="

# Clear inherited overlays before loading the base ROS environment. This avoids
# stale underlay references when the script is launched from another workspace.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
unset COLCON_CURRENT_PREFIX PYTHONPATH
export PYTHONNOUSERSITE=1

if [ -f /opt/ros/humble/setup.zsh ]; then
  # Load the default ROS 2 environment when the script is run standalone.
  # Existing overlays can still be sourced by the caller before invocation.
  source /opt/ros/humble/setup.zsh
else
  echo "[WARN] /opt/ros/humble/setup.zsh not found — assuming the ROS 2"
  echo "       environment is sourced by the caller (snap install, custom"
  echo "       prefix, container, ...). colcon will fail later if not."
fi

set -euo pipefail
cd "$WS_DIR"

STALE_CACHE=0
for cache in "$WS_DIR"/build/*/CMakeCache.txt; do
  home_dir="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$cache")"
  if [ -z "$home_dir" ]; then
    continue
  fi

  case "$home_dir" in
    "$WS_DIR"/*) ;;
    *)
      echo "[INFO] detected stale CMake cache from another workspace: $cache"
      echo "       recorded source: $home_dir"
      STALE_CACHE=1
      break
      ;;
  esac
done

if [ "$STALE_CACHE" -eq 1 ]; then
  echo "[INFO] removing stale build/install/log outputs before rebuilding."
  rm -rf "$WS_DIR/build" "$WS_DIR/install" "$WS_DIR/log"
fi

# Initialise submodules of split repos (if any). vcstool does not recurse by default, so a
# fresh `vcs import` leaves these empty — this loop is idempotent and cheap on
# already-initialised checkouts.
for repo in "$WS_DIR"/src/*/; do
  if [ -f "$repo/.gitmodules" ]; then
    echo "[SETUP] init submodules in ${repo#$WS_DIR/}"
    if ! git -C "$repo" submodule update --init --recursive; then
      echo "[ERR] submodule init failed in ${repo#$WS_DIR/}"
      echo "      check network access and GitHub auth (https / ssh)"
      exit 1
    fi
  fi
done

# Guard against duplicate carla_msgs packages when both a local and vendor copy
# are present in the workspace.
if [ -d "$WS_DIR/src/carla_msgs" ] && [ -d "$WS_DIR/src/carla_msgs_vendor" ]; then
  if [ ! -f "$WS_DIR/src/carla_msgs_vendor/COLCON_IGNORE" ]; then
    echo "[INFO] ignoring src/carla_msgs_vendor to avoid duplicate carla_msgs."
    touch "$WS_DIR/src/carla_msgs_vendor/COLCON_IGNORE"
  fi
fi

BUILD_TYPE="${BUILD_TYPE:-Release}"
echo "[INFO] CMAKE_BUILD_TYPE=$BUILD_TYPE"

echo "[BUILD] colcon build..."
colcon build \
  --packages-up-to snu_taxi_bringup snu_taxi_perception \
  --symlink-install \
  --cmake-args \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# Merge per-package compile databases into a single workspace-level file.
python3 - <<'PY'
import json
from pathlib import Path

root = Path("build")
inputs = sorted(p for p in root.glob("*/compile_commands.json") if p.parent != root)
merged = []
seen = set()

for path in inputs:
    try:
        data = json.loads(path.read_text())
    except Exception:
        continue
    for entry in data:
        key = (
            entry.get("directory"),
            entry.get("file"),
            entry.get("command") or tuple(entry.get("arguments", [])),
        )
        if key in seen:
            continue
        seen.add(key)
        merged.append(entry)

(root / "compile_commands.json").write_text(json.dumps(merged, indent=2) + "\n")
print(
    f"[INFO] merged {len(inputs)} compile_commands files into "
    f"build/compile_commands.json ({len(merged)} entries)"
)
PY

echo
echo "[OK] build complete"
echo "  -> source install/setup.zsh in the current shell if needed"
