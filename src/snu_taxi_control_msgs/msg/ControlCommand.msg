# actuation (snu_taxi_actuation) → 하위 제어기. "이 조향각·속도를 만들어라" (desired 값).
# 단위/부호: rad, 바퀴가 왼쪽으로 꺾이면 +. 속도 m/s, 가속도 m/s^2.
# 조향은 역상 4WS (delta_r = -delta_f) 를 actuation 이 만든다.

std_msgs/Header header
float64 delta_f          # [rad] 원하는 전륜 조향각
float64 delta_r          # [rad] 원하는 후륜 조향각
float64 v_target         # [m/s] 목표 속도 (>= 0)
float64 accel            # [m/s^2] 목표 종가속도 (플래너 명령 + actuation 의 경사 보상)
bool stop_request        # true: 정지·유지
bool hand_brake          # stop_request 와 함께일 때만 하위 제어기가 전달
