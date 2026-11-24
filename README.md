# carla_snu_taxi_project

CARLA 0.9.16 위에서 도는 SNU 자율주행 택시 스택의 **통합 저장소**입니다. 스택 전체를 띄우는
launch(bringup), 플래너 뒤의 하위 제어 체인, RViz 패널, 그리고 나머지 저장소를 받는 `vcstool`
manifest가 들어 있습니다. 지도는 서울대 공대 지역(`snu_eng_upper`), 차량은 4WS
`vehicle.snu.zoox`입니다.

## 패키지

| 패키지 | 내용 |
|---|---|
| `snu_taxi_bringup` | 통합 launch `snu_taxi_ad_carla.launch.py`, 설정(`config/`), RViz 설정, 보조 스크립트(트래픽·주차 차량 스폰, spectator 추종, GT 시각화, waypoint 주행) |
| `snu_taxi_control_msgs` | 제어 체인 메시지: `ControlCommand`(actuation → 하위 제어기), `ActuatorCommand`(하위 제어기 → 어댑터) |
| `snu_taxi_lower_controller` | `lower_legacy`(바퀴각 그대로, 가속도 → 실측 페달 맵 역변환 throttle/brake)와 `carla_control_adapter`(CARLA 차량 명령, 워치독, 속도 안전장치) |
| `snu_taxi_rviz_panels` | RViz `ControlPlots` 패널: 조향(명령 vs 실측), 속도·페달, 위치추정 오차 롤링 플랏 |

## Workspace 구조

이 저장소를 `<ws>/src/carla_snu_taxi_project`에 두고, 나머지 저장소를 `.repos`로 같은 `src/` 아래에
받습니다.

```text
<ws>/
└── src/
    ├── carla_snu_taxi_project/      (이 저장소)
    ├── snu_taxi_interfaces/         공용 메시지 (ObjectStateArray, GoalRequest, PlannerCommand ...)
    ├── snu_taxi_perception/         CARLA GT 물체·자세 relay (object_detection_node, localization_node)
    ├── snu_taxi_offline_route/      offline 지도 자산(snu_taxi_offline_map) + 전역 경로(snu_taxi_route_planner)
    ├── snu_taxi_actuation/          (가속도, 곡률) → 4WS 바퀴각 + 속도 기준
    ├── snu_taxi_sampling_planner/   규칙 기반 샘플링 플래너 (기본)
    ├── snu_taxi_rl_planner/         학습 정책(PlanT-Flow) 플래너
    ├── carla-ros-bridge/            CARLA ROS 2 bridge (fork)
    └── ros-carla-msgs/              carla_msgs (fork)
```

`derived_object_msgs`(bridge의 `/carla/objects` 메시지)는 workspace에 받지 않고 apt 패키지를 씁니다
(아래 요구 사항).

`planner:=rl`은 정책 코드와 체크포인트가 든 학습 저장소(기본 `<ws>/src/SNU_Tak`, `plant2_root:=`로 변경)와
torch가 깔린 python(`rl_python:=`)이 따로 필요합니다.

## 요구 사항

- Ubuntu 22.04, ROS 2 Humble
- CARLA 0.9.16 서버 — SNU 지도(`snu_eng_upper`)와 `vehicle.snu.*` 블루프린트가 들어 있는 packaged 빌드
- CARLA Python API 0.9.16 (`pip install carla==0.9.16` 또는 `$CARLA_ROOT/PythonAPI/carla/dist`의 wheel).
  launch는 import 가능한 `carla`, `$CARLA_PYTHONAPI_ROOT`, `$CARLA_ROOT/PythonAPI/carla` 순으로 찾습니다.
- `python3-vcstool`, `python3-colcon-common-extensions`, zsh (보조 스크립트가 zsh)
- `derived_object_msgs`: `sudo apt install ros-humble-derived-object-msgs`
  (또는 `rosdep install --from-paths src --ignore-src -y`)

## 받기와 빌드

```bash
mkdir -p ~/snu_taxi_ws/src && cd ~/snu_taxi_ws/src
git clone https://github.com/SNU-Tak/carla_snu_taxi_project.git
cd ~/snu_taxi_ws
vcs import src < src/carla_snu_taxi_project/carla_snu_taxi_project.repos

# 방법 1: helper (overlay 정리 후 colcon build --packages-up-to snu_taxi_bringup ...)
src/carla_snu_taxi_project/scripts/build_workspace.sh

# 방법 2: colcon 직접
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
```

`PYTHONNOUSERSITE=1`은 **빌드할 때만** 씁니다. `~/.local`의 python 패키지가 빌드 도구에 섞이지 않게
하기 위한 것이고, 실행할 때는 붙이지 않습니다.

## 실행

CARLA 서버를 먼저 띄운 뒤:

```bash
source install/setup.bash
ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py carla_port:=2000
```

인자 없이 띄우면 zoox를 `snu_eng_upper`의 기본 출발점에 스폰하고 기본 목표 `(-48, 554)`로 샘플링
플래너가 주행합니다. `scripts/run_snu_taxi.sh`는 같은 launch를 부르는 얇은 래퍼입니다.

자주 쓰는 인자:

| 인자 | 기본값 | 설명 |
|---|---|---|
| `planner` | `sampling` | `sampling` \| `rl` |
| `goal_x`, `goal_y` | `-48.0`, `554.0` | 시작 목표 (map frame, m). 비우면 `auto_goal_distance`만큼 앞으로 자동 경로 |
| `goal_yaw_deg` | (빈 값) | 목표 차선 방향 지정 (선택) |
| `lap_route` | (빈 값) | waypoint 파일 경로. 주면 `drive_waypoints`가 목표를 순서대로 내고 마지막 waypoint에서 멈춤 (`goal_x/goal_y` 무시) |
| `map_dir` | (빈 값) | offline 지도 폴더. 비우면 town의 폴더 (`snu_taxi_offline_map/assets/snu_upper_eng_v1`) |
| `town` | `snu_eng_upper` | CARLA 맵 |
| `carla_host`, `carla_port` | `localhost`, `2000` | CARLA 서버 |
| `spawn_traffic` | `false` | 주행·정차 트래픽 (`config/carla_scene_params.yaml`) |
| `spawn_parked_vehicles` | `false` | `true`(지도의 주차 차선 채움) \| `false` |
| `spawn_rgb_camera`, `spawn_lidar` | `false`, `false` | 카메라·LiDAR 스폰. 읽는 노드가 없어 RViz·녹화용 |
| `v_nom` | (빈 값) | 순항 속도 [m/s]. 비우면 yaml의 5.56 |
| `v_max` | (빈 값) | 체인 속도 상한 [m/s] |
| `speed_cap_mps` | (빈 값) | 공통 속도 상한: 이 속도 이상이면 actuation이 가속 명령을 0 이하로 자름 |
| `rviz` | `true` | RViz 실행 (`rviz_config`로 설정 파일 변경) |
| `follow_spectator` | `true` | CARLA spectator가 ego를 따라감 (`false`면 자유 시점) |
| `fixed_delta_seconds` | `0.05` | sim tick (bridge는 항상 동기 모드) |

전체 목록은 `ros2 launch snu_taxi_bringup snu_taxi_ad_carla.launch.py --show-args`.

RViz에서 **2D Goal Pose**(방향 포함)나 **Publish Point**(방향 없음, 가장 가까운 차선 방향)로 목표를
바꿀 수 있습니다.

## 노드

launch가 띄우는 노드:

- `snu_taxi_perception/object_detection_node` — CARLA GT 물체 → `/perception/objects` (ego 제외, 거리 제한 없음; 입력 범위는 각 플래너가 정함)
- `snu_taxi_perception/localization_node` — CARLA GT odometry → `/localization/<ego>/odometry`
- `snu_taxi_route_planner/route_planner_node` (+ `rviz_goal_adapter`, `point_goal_adapter`) — 전역 경로 `/perception/<ego>/route/center`
- `snu_taxi_sampling_planner/sampling_planner_node` (`planner:=rl`이면 `snu_taxi_rl_planner`) — `/planning/<ego>/command` (가속도, 곡률)
- `snu_taxi_actuation/actuation_node` → `snu_taxi_lower_controller/lower_legacy` → `carla_control_adapter`
- `carla_ros_bridge` + `carla_spawn_objects` (ego 스폰), `drive_waypoints` (`lap_route`일 때)
- 보조: 트래픽·주차 차량 스폰, spectator 추종, GT 시각화(`/viz/all_vehicles_gt`, `/planner/object_velocity_markers`), 종료 시 actor 정리

## 토픽 흐름

```text
/carla/<ego>/odometry ──► localization_node ──► /localization/<ego>/odometry
/carla/objects ─────────► object_detection_node ► /perception/objects
goal (RViz / goal_x,y / lap_route) ► /route_planner/<ego>/goal_request ► route_planner ► /perception/<ego>/route/center

planner ── /planning/<ego>/command (PlannerCommand: accel, curvature) ──► actuation_node
actuation_node ── /control/<ego>/command (ControlCommand: 바퀴각, v_target, accel) ──► lower_legacy
lower_legacy ── /control/<ego>/actuator (ActuatorCommand: 바퀴각, throttle, brake) ──► carla_control_adapter
carla_control_adapter ── /carla/<ego>/vehicle_control_cmd ──► CARLA
/carla/<ego>/wheel_odometry, /localization/<ego>/odometry ──► carla_control_adapter (속도 안전장치)
```

`carla_control_adapter`만 `/carla/<ego>/vehicle_control_cmd`를 씁니다. `lower_controller:=none`이면
하위 제어기를 띄우지 않으므로 같은 토픽으로 다른 노드를 붙일 수 있습니다. GT 토픽과 비교 방법은
[`docs/carla_gt_topics.md`](docs/carla_gt_topics.md)에 있습니다.

### 하위 제어 체인

- `lower_legacy`(노드 이름 `lower_controller`): 바퀴각 목표는 그대로 넘기고, 가속도 명령은 현재 속도의
  실측 페달 맵 행(`pedal_map_zoox.yaml`)을 역변환해 throttle / brake로 바꿉니다. 관성 주행 가속도 주변은
  감대(`control_accel_deadband`, `control_brake_deadband`), 목표 속도 ~0이고 저속이면 정지 유지 brake
  (`control_stop_hold_brake`), 첫 odometry 전에는 throttle 0 + 정지 유지 brake, `stop_request`는 brake 1.0.
  비유한 명령은 버립니다(어댑터 워치독이 처리).
- `carla_control_adapter`: 바퀴각을 CARLA `steer` / `rear_steer`(±`vehicle_delta_*_max_deg`로 정규화)로
  바꿔 보냅니다. 명령이 0.3 s(sim) 넘게 끊기거나 첫 명령 전이면 brake 1 유지, sim 시각이 뒤로 가면
  (CARLA 재시작) 첫 명령 전 상태로, 종료 시 brake + hand brake 한 번. 속도 안전장치는 바퀴 속도로
  과속(`v_max` + 여유), 바퀴 vs 추정 속도 불일치, 추정 끊김을 보고 명령을 throttle 0 / brake 1로 덮어씁니다.

## 참고

- 차량·체인 공통값은 `config/snu_taxi_ad_params.yaml`의 `snu_taxi_vehicle` 섹션, 페달 맵은
  `config/pedal_map_zoox.yaml`(`pedal_map:=`), 하위 제어기·어댑터 파라미터는
  `config/control_chain_params.yaml`에 있습니다.
- 같은 CARLA 서버에 bridge가 이미 붙어 있으면 launch는 CARLA를 건드리기 전에 멈춥니다. 이전 실행이
  남긴 ego·트래픽·주차 차량과 센서는 시작할 때 정리합니다 (`cleanup_stale_scenario_actors`).
- 카메라·LiDAR 구성은 `config/sensor_profiles/zoox_ot128_2_qt128_2_realtime.yaml` 하나이고
  (`spawn_rgb_camera` / `spawn_lidar`로 켭니다).
- `scripts/run_traffic.sh`로 스택이 떠 있는 동안 트래픽만 따로 켜고 끌 수 있습니다.

## 출처·라이선스

INRoL 연구실의 `INRoL-HSB/carla_hsb_project`(비공개)를 가져와 SNU Taxi 프로젝트에 맞게 수정해 사용했습니다.
SNU 캠퍼스 지도와 zoox 차량용 bringup, 두 planner가 함께 쓰는 구동 체인, CARLA GT perception 연결을 넣고,
연구실 전용 planner·제어기·센서·도구는 뺐습니다. 라이선스는 Apache-2.0입니다([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)).
