# 하위 제어기 → 차량 어댑터 (carla_control_adapter). 액추에이터 수준 명령.
# 조향: 바퀴각 목표 [rad], 바퀴가 왼쪽으로 꺾이면 +.

std_msgs/Header header
float64 delta_f          # [rad] 전륜 바퀴각 목표
float64 delta_r          # [rad] 후륜 바퀴각 목표
float64 throttle         # [0, 1]
float64 brake            # [0, 1]
bool hand_brake
