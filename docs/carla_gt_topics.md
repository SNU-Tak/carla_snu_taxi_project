# CARLA Ground Truth 토픽 가이드

CARLA + `carla-ros-bridge` 조합에서 **ground truth (GT)** 로 쓸 수 있는 ROS 2
토픽과, 스택 출력 토픽을 GT와 비교하는 방법을 정리한다.

대상: `snu_taxi_bringup/launch/snu_taxi_ad_carla.launch.py` 로 띄운 스택.

이 문서는 **"GT가 어디서 나오는가 / 어떻게 비교하는가"** 만 다룬다. 모듈 간 IO 경계
(누가 무엇을 subscribe/publish 하는지) 는 `snu_taxi_perception` 저장소의
`docs/IO_TABLE.md` 참조.

## 0. 사전 조건

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic list
```

GT 토픽 대부분은 bridge 의 **pseudo sensor** 로 생성된다. 어떤 pseudo sensor를
띄울지는 `config/ego_vehicle.json` (launch arg `ego_config`) 이 결정한다.
현재 기본 구성은 `sensor.pseudo.objects` (world 단위),
`sensor.pseudo.tf`, `sensor.pseudo.odom`, `sensor.pseudo.wheel_odom` (ego 부착)이고,
launch 가 `sensor.pseudo.actor_list` 를 더한다.

## 1. Ego GT

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/carla/<ego>/odometry` | `nav_msgs/Odometry` | **ego GT pose + twist.** CARLA actor transform / velocity 를 그대로 ROS 변환한 값. `header.frame_id = map`, `child_frame_id = <ego>` |
| `/tf` (`map` → `<ego>`) | `tf2_msgs/TFMessage` | 위와 동일한 GT pose 를 TF 로 broadcast (`sensor.pseudo.tf`) |
| `/carla/<ego>/vehicle_status` | `carla_msgs/CarlaEgoVehicleStatus` | GT 속도 (scalar), 가속도, orientation, 그리고 실제 적용된 control (throttle/steer/brake) |
| `/carla/<ego>/vehicle_info` | `carla_msgs/CarlaEgoVehicleInfo` | 차량 physics / wheel 위치 등 static 정보 (TRANSIENT_LOCAL — 나중에 붙어도 수신됨) |
| `/carla/<ego>/wheel_odometry` | `carla_msgs/CarlaWheelOdometry` | per-wheel encoder (`wheel_omega`, `wheel_steer`, `wheel_radius`). GT 강체운동에서 역산한 **ideal rolling** 값으로, slip 은 재현하지 않음 |

`<ego>` 는 launch arg `ego_role_name` (기본 `ego_vehicle`).

> `sensor.pseudo.wheel_odom` 은 이 프로젝트가 쓰는 bridge fork 의 확장이다.
> 원본 `carla-ros-bridge` 에는 없다.

## 2. 동적 객체 GT

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/carla/objects` | `derived_object_msgs/ObjectArray` | **모든 vehicle / walker actor 의 GT.** ego 자신은 제외 |

`derived_object_msgs/Object` 의 주요 field (bridge 가 채우는 항목):

- `id` — CARLA actor id (프레임 간 유지되므로 association GT 로 사용 가능)
- `pose` — `map` frame 기준 GT pose
- `twist` — GT linear / angular velocity
- `accel` — GT acceleration
- `shape` — `SolidPrimitive.BOX`, `dimensions = [2·extent.x, 2·extent.y, 2·extent.z]`
  (즉 **full size**, half-extent 아님)
- `classification`, `classification_certainty` — vehicle/pedestrian 등 (blueprint
  attribute 로부터 판별되는 경우에만 `object_classified = true`)

`header.frame_id` 는 `map`.

건물·연석 같은 정지 구조물은 CARLA 의 vehicle/walker actor 가 아니므로
`/carla/objects` 에 **나오지 않는다**. 플래너는 정적 경계로 offline map 의 도로 경계를 쓴다.

## 3. 시뮬레이터 / 센서 원본

| 토픽 | 타입 | 비고 |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | sync mode 에서 CARLA 시간. 모든 노드가 `use_sim_time=true` |
| `/carla/status` | `carla_msgs/CarlaStatus` | frame, `fixed_delta_seconds`, sync 여부 |
| `/carla/world_info` | `carla_msgs/CarlaWorldInfo` | map 이름 + OpenDRIVE 원본 |
| `/carla/<ego>/<lidar_id>` | `sensor_msgs/PointCloud2` | LiDAR raw (`spawn_lidar:=true` 일 때만) |
| `/carla/<ego>/<camera_id>/image` (+ `/camera_info`) | `sensor_msgs/Image`, `CameraInfo` | camera raw + intrinsic (`spawn_rgb_camera:=true` 일 때만) |
| `/carla/<ego>/imu` | `sensor_msgs/Imu` | |
| `/carla/<ego>/gnss` | `sensor_msgs/NavSatFix` | |

LiDAR / camera 는 기본으로 꺼져 있다 (읽는 노드가 없음). 켜면 `<id>` 는 **sensor profile 에
따라 달라진다** (`config/sensor_profiles/zoox_ot128_2_qt128_2_realtime.yaml`).
실제 이름은 `ros2 topic list` 로 확인하는 것이 가장 확실하다.

## 4. 스택 출력 (GT 와 비교할 대상)

| 토픽 | 타입 | 대응 GT |
|---|---|---|
| `/localization/<ego>/odometry` | `nav_msgs/Odometry` | `/carla/<ego>/odometry` (지금은 그대로 relay) |
| `/perception/objects` | `snu_taxi_interfaces/ObjectStateArray` | `/carla/objects` 그대로 (`object_id` = `id`) |
| `/perception/<ego>/route/{center,left,right}` | `nav_msgs/Path` | offline map lane (GT 성격) |

좌표계는 모두 `map` frame, yaw 는 map Z 축 기준 [rad].

perception 은 CARLA GT 만 낸다. `/perception/objects` 는 ego 를 뺀 월드의 모든 물체를 거리 제한
없이 내보내고, 입력 범위는 각 planner 가 정한다 (sampling `object_range` 60 m 원, rl PlanT 타원
앞 100 m / 옆·뒤 50 m). `localization_node` 도 `/carla/<ego>/odometry` 를 그대로 relay 한다.
따라서 두 토픽을 GT 와 비교하면 차이는 0 이다 (frame 변환·클래스 필터만 있음). 다른
추정기를 붙일 때는 같은 토픽을 그대로 대체하면 된다.

**`ObjectState`** (`/perception/objects` 의 `ObjectStateArray.objects[]`)

| field | 타입 | 의미 |
|---|---|---|
| `object_id` | uint32 | CARLA actor id |
| `x`, `y`, `z`, `yaw` | float32 | map frame pose |
| `vx`, `vy`, `vz`, `yaw_rate` | float32 | map frame 속도 / heading rate |
| `dx`, `dy`, `dz` | float32 | box 크기 [m] (**full size**) |
| `confidence` | float32 | GT 라서 항상 1 |
| `object_classified`, `class_id` | bool, uint8 | 분류 여부 / class |
| `predicted_only`, `is_landmark` | bool | GT relay 는 항상 false |

비교용 녹화 예:

```bash
ros2 bag record /clock /carla/ego_vehicle/odometry \
  /localization/ego_vehicle/odometry \
  /carla/objects /perception/objects
```

## 5. 좌표계 주의사항

- 모든 GT 토픽은 `map` frame 기준. bridge 가 CARLA 의 left-handed UE 좌표를
  ROS (right-handed, x-forward / y-left / z-up) 로 변환해서 publish 한다.
- 통합 launch 는 `map` → `world` static transform 을 identity 로 하나 더 띄운다
  (`static_tf_map_world`) — `world` frame 을 기대하는 노드 호환용.
- `map` 원점은 CARLA world 원점이다. offline map asset 의 lane 좌표도 같은
  `map` frame 을 쓴다.
