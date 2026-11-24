#!/usr/bin/env zsh
# run_traffic.sh — 스택(./run_snu_taxi.sh)이 떠 있는 상태에서 트래픽만 따로 켜고 끈다 (다른 터미널).
# run_snu_taxi.sh 처럼 워크스페이스 루트에 심링크해서 쓴다 (경로를 루트 기준으로 찾음):
#   ln -s src/carla_snu_taxi_project/scripts/run_traffic.sh .
#
#   ./run_traffic.sh                 # 런치 spawn_traffic:=true 와 같은 설정 (carla_scene_params.yaml)
#   ./run_traffic.sh --count 10      # 뒤에 붙인 인자가 우선 (spawn_traffic.py 인자 그대로)
#   Ctrl+C (또는 kill)               # 이 스크립트가 만든 차량을 지우고 끝남 → 다시 실행하면 다시 켜짐
#
# 자주 쓰는 인자: --count N (총 대수), --moving-fraction F (주행 비율, 나머지 정차),
#   --speed-kmh V (주행 기본 속도), --radius R (ego 주변 스폰 반경 m), --seed S (배치 시드)
#
# 시뮬 틱은 브리지가 돌리고 이 스크립트는 wait_for_tick 만 한다 (동기 모드와 충돌 없음).
# CARLA 예제 generate_traffic.py 는 쓰지 말 것 — 자기가 world.tick() 을 돌리고 끝날 때 동기
# 모드를 풀어 버려 스택이 깨진다. kill -9 로 죽이면 정리를 못 해 차량이 남는데, 다음
# ./run_snu_taxi.sh 실행 때 런치의 정리 단계가 traffic_* 차량을 지운다.
set -e
WS="$(cd "$(dirname "$0")" && pwd)"
BRINGUP="$WS/src/carla_snu_taxi_project/src/snu_taxi_bringup"
CFG="$BRINGUP/config/carla_scene_params.yaml"
SCRIPT="$BRINGUP/scripts/spawn_traffic.py"

# carla_scene_params.yaml 의 traffic_* 값을 런치와 같은 인자로 (한 줄에 하나씩)
ARGS=("${(@f)$(python3 - "$CFG" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
def mix(key):
    m = d.get(key)
    if not isinstance(m, dict):
        return None
    parts = ["%s:%g" % (str(k).strip(), float(v)) for k, v in m.items() if float(v) > 0.0]
    return ",".join(parts) or None
opts = [("--count", "traffic_count", 24), ("--moving-fraction", "traffic_moving_fraction", 0.85),
        ("--speed-kmh", "traffic_speed_kmh", 7.5), ("--fast-fraction", "traffic_fast_fraction", 0.5),
        ("--fast-factor", "traffic_fast_factor", 1.0), ("--slow-fraction", "traffic_slow_fraction", 0.25),
        ("--slow-factor", "traffic_slow_factor", 0.6), ("--radius", "traffic_radius", 150.0),
        ("--relocate-min-ego-gap", "traffic_relocate_min_ego_gap", 60.0),
        ("--seed", "traffic_seed", 11)]
out = ["--host", "localhost", "--port", "2000", "--role-name", "ego_vehicle"]
for flag, key, default in opts:
    out += [flag, str(d.get(key, default))]
out += ["--middle-lanes-only", str(d.get("traffic_middle_lanes_only", True)).lower()]
for flag, key in (("--vehicle-mix", "traffic_vehicle_mix"),
                  ("--parked-vehicle-mix", "traffic_parked_vehicle_mix")):
    m = mix(key)
    if m:
        out += [flag, m]
print("\n".join(out))
PY
)}")

echo "[run_traffic] spawn_traffic.py ${ARGS[*]} $*"
echo "[run_traffic] Ctrl+C 로 끄면 이 스크립트가 만든 차량을 지운다"
# Ctrl+C 뿐 아니라 kill(SIGTERM)·터미널 닫기(SIGHUP)도 KeyboardInterrupt 로 바꿔 spawn_traffic.py 의
# 정리(finally: 만든 차량 삭제)를 탄다. 백그라운드로 띄워 SIGINT 가 무시 상태로 물려와도 되살린다.
exec python3 -u - "$SCRIPT" "${ARGS[@]}" "$@" <<'EOF_PY'
import runpy, signal, sys

def _stop(signum, frame):
    raise KeyboardInterrupt

for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, _stop)
script = sys.argv[1]
sys.argv = [script] + sys.argv[2:]
runpy.run_path(script, run_name="__main__")
EOF_PY
