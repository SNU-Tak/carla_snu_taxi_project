#!/usr/bin/env zsh
# run_snu_taxi.sh — SNU Taxi AD 스택 런치 래퍼 (복붙 줄바꿈/이스케이프 사고 방지용)
# 워크스페이스 루트에 복사(또는 심링크)해서 사용:
#   ln -s src/carla_snu_taxi_project/scripts/run_snu_taxi.sh .
#
# 사용법:
#   ./run_snu_taxi.sh                       # 기본 (launch 기본값 그대로)
#   ./run_snu_taxi.sh foo:=bar              # launch 인자 그대로 전달
#
# 설정은 전부 launch 기본값이다. 즉 아래 두 줄은 같은 것을 띄운다:
#   ./run_snu_taxi.sh
#   ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py
# (차량 vehicle.snu.zoox, town snu_eng_upper, 물체·자세 CARLA GT,
#  planner sampling, 카메라·LiDAR 끔.)

set -e
WS="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.zsh
source "$WS/install/setup.zsh"

# 자주 쓰는 인자 (그대로 뒤에 붙이면 됨):
#   goal_x:=106.15 goal_y:=137.81  시작 목표 (map frame)
#   spawn_traffic:=true       주행·정차 트래픽 스폰 (carla_scene_params.yaml)
#   spawn_rgb_camera:=true    카메라 스폰 (RViz 카메라·Chase 패널용, 기본 끔)
#   spawn_lidar:=true         LiDAR 스폰 (RViz 점군용, 기본 끔)
#   follow_spectator:=false   CARLA 화면을 자유롭게 둘러볼 때
#   localization_log_level:=debug  (perception / planning / control
#                             도 같은 꼴) 그 모듈 노드만 DEBUG 로그. 값은
#                             debug/info/warn/error, 기본은 빈 값 = log_level(기본
#                             info) 을 따름. control = actuation, 하위 제어기,
#                             CARLA 어댑터.
#                             log_level:=debug 는 rcl 내부까지 켜져서 터미널이 넘친다.
#
# 구동: 플래너(planner:=sampling 기본 | rl)가 (가속도, 곡률)을 /planning/<ego>/command 로
# 내고 snu_taxi_actuation -> 하위 제어기 -> carla_control_adapter 가 차를 구동한다
# (어댑터만 /carla/<ego>/vehicle_control_cmd 를 쓴다). 하위 제어기를 직접 붙이려면
# lower_controller:=none (/control/<ego>/command -> /control/<ego>/actuator).
exec ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py "$@"
