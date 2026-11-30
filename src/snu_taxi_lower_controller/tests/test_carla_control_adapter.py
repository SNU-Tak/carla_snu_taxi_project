"""carla_control_adapter 오프라인 테스트 (ROS 그래프·CARLA 불필요).

대상: C++ 어댑터 코어 (include/snu_taxi_lower_controller/carla_adapter.hpp) 의 테스트 전용
Python binding (모듈 carla_control_adapter, build 디렉터리가 PYTHONPATH 에 들어감). 부호·스케일은
carla_adapter.hpp 의 명령 매핑 (steer = clampf(-df/delta_f_max, -1, 1), float32) 기준.
노드 수준 회귀 (첫 /clock 전 명령, 속도 안전장치) 는 노드의 상태 기계 (AdapterCore) 를
시각을 직접 넣어 부른다 (노드 껍데기는 메시지·타이머만 옮김).

실행: colcon test --packages-select snu_taxi_lower_controller
      (직접: PYTHONPATH=<ws>/build/snu_taxi_lower_controller python3 -m pytest -q tests/test_carla_control_adapter.py)
"""

import array
import math
import re

import pytest


@pytest.fixture(scope='module')
def ad():
    import carla_control_adapter
    return carla_control_adapter


@pytest.fixture(scope='module')
def dmax(ad):
    return ad.wheel_angle_limit(35.0)


# ── 조향 한계: float32 값 ───────────────────────────────────────────────

def test_wheel_angle_limit_float32(ad):
    np = pytest.importorskip('numpy')
    f = np.float32
    for deg in (35.0, 33.0, 20.0, 45.5):
        ref = float(f(deg) * f(math.pi) / f(180.0))   # (float)deg * M_PIf32 / 180.0f
        assert ad.wheel_angle_limit(deg) == ref
    assert ad.wheel_angle_limit(35.0) == pytest.approx(math.radians(35.0), abs=1e-7)
    assert ad.wheel_angle_limit(0.0) == 0.0
    assert ad.wheel_angle_limit(-5.0) == 0.0          # std::max(0.0f, ...)


# ── 조향 정규화: 바퀴각 좌+ -> CARLA 우+ ────────────────────────────────

def test_steer_sign_and_scale(ad, dmax):
    # 바퀴가 왼쪽 (+) -> CARLA steer 음수
    assert ad.normalized_steer(0.2, dmax) == pytest.approx(-0.2 / dmax, abs=1e-6)
    assert ad.normalized_steer(0.2, dmax) < 0.0
    assert ad.normalized_steer(-0.2, dmax) == pytest.approx(0.2 / dmax, abs=1e-6)
    assert ad.normalized_steer(dmax, dmax) == -1.0
    assert ad.normalized_steer(1.0, dmax) == -1.0      # 한계 밖 -> 클램프
    assert ad.normalized_steer(-1.0, dmax) == 1.0
    assert ad.normalized_steer(0.0, dmax) == 0.0
    assert ad.normalized_steer(1e39, dmax) == -1.0     # float32 캐스트 inf -> 클램프
    # delta_max <= 1e-6f -> 0 (C++ 와 같음; 후륜 조향 끔)
    assert ad.normalized_steer(0.3, 0.0) == 0.0
    assert ad.normalized_steer(0.3, 1e-7) == 0.0
    assert ad.normalized_steer(0.3, -0.5) == 0.0


def test_steer_bit_exact_vs_cpp_float32(ad, dmax):
    np = pytest.importorskip('numpy')
    f = np.float32
    dmax32 = f(35.0) * f(math.pi) / f(180.0)    # 35.0f * M_PIf32 / 180.0f
    assert float(dmax32) == dmax
    inputs = [float(d) for d in np.linspace(-1.0, 1.0, 4001).astype(np.float32)]
    inputs += [float(dmax32), -float(dmax32),
               float(np.nextafter(dmax32, f(0))), float(np.nextafter(dmax32, f(1)))]
    for d in inputs:
        ref = float(max(f(-1.0), min(f(1.0), -f(d) / dmax32)))
        assert ad.normalized_steer(d, dmax) == ref, d


def test_actuator_to_carla(ad, dmax):
    c = ad.actuator_to_carla(0.1, -0.05, 0.4, 0.0, False, dmax, dmax)
    assert c.steer == pytest.approx(-0.1 / dmax, abs=1e-6)
    assert c.rear_steer == pytest.approx(0.05 / dmax, abs=1e-6)
    assert (c.throttle, c.brake, c.hand_brake) == (0.4, 0.0, False)
    c = ad.actuator_to_carla(0.0, 0.0, 1.3, 2.0, True, dmax, dmax)
    assert (c.throttle, c.brake, c.hand_brake) == (1.0, 1.0, True)
    c = ad.actuator_to_carla(0.0, 0.0, -0.2, -1.0, False, dmax, dmax)
    assert (c.throttle, c.brake) == (0.0, 0.0)
    # delta_r_max = 0 -> rear_steer 0
    c = ad.actuator_to_carla(0.1, 0.3, 0.0, 0.0, False, dmax,
                             ad.wheel_angle_limit(0.0))
    assert c.rear_steer == 0.0 and c.steer == pytest.approx(-0.1 / dmax, abs=1e-6)


@pytest.mark.parametrize('values', [
    (float('nan'), 0.0, 0.0, 0.0), (0.0, float('inf'), 0.0, 0.0),
    (0.0, 0.0, float('nan'), 0.0), (0.0, 0.0, 0.0, -float('inf')),
])
def test_non_finite_actuator_command_is_dropped(ad, dmax, values):
    assert ad.actuator_to_carla(*values, False, dmax, dmax) is None


def test_brake_hold_keeps_last_steering(ad, dmax):
    hold = ad.brake_hold(None, True)
    assert (hold.steer, hold.rear_steer, hold.throttle, hold.brake,
            hold.hand_brake) == (0.0, 0.0, 0.0, 1.0, True)
    last = ad.actuator_to_carla(0.2, -0.1, 0.6, 0.0, False, dmax, dmax)
    hold = ad.brake_hold(last, last.hand_brake)
    assert (hold.steer, hold.rear_steer) == (last.steer, last.rear_steer)
    assert (hold.throttle, hold.brake, hold.hand_brake) == (0.0, 1.0, False)


# ── 워치독 (이진수로 정확한 시각만 사용) ─────────────────────────────────

def test_watchdog_sequence(ad):
    W = ad.CommandWatchdog
    wd = W(0.25)
    assert wd.check(0.0) == W.NO_COMMAND          # 첫 명령 전: 제동 유지
    assert wd.check(5.0) == W.NO_COMMAND
    wd.on_command(10.0)
    assert wd.check(10.0) == W.FRESH
    assert wd.check(10.25) == W.FRESH             # age == timeout: 아직 신선 (strict >)
    assert wd.check(10.375) == W.STALE
    assert wd.age(10.375) == 0.375
    wd.on_command(10.5)
    assert wd.check(10.5625) == W.FRESH           # 재개
    assert wd.check(9.0) == W.CLOCK_JUMP          # sim time 역행 (CARLA 재시작)
    assert wd.check(9.0) == W.NO_COMMAND          # 첫 명령 전 상태로 복귀


def test_watchdog_tick_boundary_is_deterministic(ad):
    # 20 Hz sim tick: 마지막 명령 후 6 tick = 0.3 s (float 잡음 +-1e-14) 는 아직 신선,
    # 7 tick = 0.35 s 에서 stale.
    W = ad.CommandWatchdog
    for start in (100.05, 1234.15, 0.1):
        wd = W(0.3)
        wd.on_command(start)
        t6 = start + 6 * 0.05
        assert abs((t6 - start) - 0.3) < 1e-9
        assert wd.check(t6) == W.FRESH
        assert wd.check(start + 7 * 0.05) == W.STALE
        wd.on_command(start + 7 * 0.05)
        assert wd.check(start + 7 * 0.05 - 1e-12) == W.FRESH   # 잡음은 역행 아님


@pytest.mark.parametrize('timeout', [0.0, -0.1, float('nan'), float('inf')])
def test_watchdog_rejects_invalid_timeout(ad, timeout):
    with pytest.raises(ValueError):
        ad.CommandWatchdog(timeout)


def test_clock_seconds(ad):
    # use_sim_time 이고 첫 /clock 전이면 rclpy now() == 0 ns -> 시계 미시작 (None)
    assert ad.clock_seconds(0) is None
    assert ad.clock_seconds(-5) is None
    assert ad.clock_seconds(11_875_000_000) == 11.875
    assert ad.clock_seconds(1) == 1.0e-9


def test_watchdog_command_before_clock_arms_on_first_tick(ad):
    # 회귀 (CARLA 런 t2_bs / t3_lc): 첫 /clock 전 명령의 수신 시각을 0.0 으로 적으면
    # 첫 유효 tick 에서 age = sim 시각 전체 (11.90 s) -> 방금 통과한 명령 뒤에 brake 1
    # + 거짓 경고. 시각 미상 (None) 으로 받고 첫 check() 의 시각으로 무장해야 한다.
    W = ad.CommandWatchdog
    wd = W(0.25)
    wd.on_command(None)
    assert wd.check(11.875) == W.FRESH            # 첫 유효 tick: 무장 (STALE 아님)
    assert wd.age(11.875) == 0.0
    assert wd.check(12.125) == W.FRESH            # 무장 후 timeout 까지 신선
    assert wd.check(12.25) == W.STALE             # 그 뒤 명령이 없으면 제동
    assert wd.age(12.25) == 0.375
    # 정상 수신이 다시 오면 그 시각 기준 (보류 상태가 남지 않음)
    wd.on_command(12.5)
    assert wd.check(12.5) == W.FRESH
    assert wd.check(12.875) == W.STALE
    # 시계 미시작 명령이 STALE 상태를 덮어써도 다음 tick 에서 바로 무장
    wd.on_command(None)
    assert wd.check(13.0) == W.FRESH


def _ns(t):
    """sim 시각 [s] -> 노드 시계 [ns] (노드가 보는 값과 같게 정수 ns 를 거친다)."""
    return int(round(t * 1e9))


def _logs(core, level):
    return [text for lvl, text in core.take_logs() if lvl == level]


def _pedals(c):
    return (c.throttle, c.brake, c.hand_brake)


def test_node_command_before_first_clock_no_spurious_brake(ad):
    """노드 수준 회귀: 첫 /clock 전 명령 -> 첫 sim tick 에 거짓 STALE 제동이 없다."""
    core = ad.AdapterCore(ad.AdapterParams(summary_period_s=0.0), use_sim_time=True)
    # 첫 /clock 전: sim timer 는 아무것도 안 하고, steady 타이머가 첫 명령 전 제동
    assert core.on_timer(None) is None
    cancel, c = core.on_preclock_timer(None)
    assert not cancel and _pedals(c) == (0.0, 1.0, True)
    # 첫 명령도 /clock 전에 도착 -> 그대로 통과
    c = core.on_actuator(0.0, 0.0, 0.25, 0.0, False, None)
    assert _pedals(c) == (0.25, 0.0, False)
    assert core.on_preclock_timer(None) == (False, None)   # 명령을 받았으니 더 제동하지 않음
    core.take_logs()
    # 첫 /clock (주행 중 sim 11.875 s): steady 타이머는 멈추고, 첫 sim tick 에 거짓 STALE 제동·경고가 없어야 함
    now = ad.clock_seconds(_ns(11.875))
    assert core.on_preclock_timer(now) == (True, None)
    assert core.on_timer(now) is None and not _logs(core, 'warn')
    assert core.mode == 'pass'
    # 워치독은 11.875 에 무장: +0.25 s 신선, +0.375 s (> 0.3) 에서 제동
    assert core.on_timer(ad.clock_seconds(_ns(12.125))) is None and not _logs(core, 'warn')
    c = core.on_timer(ad.clock_seconds(_ns(12.25)))
    assert _pedals(c) == (0.0, 1.0, False) and core.mode == 'hold'
    warns = _logs(core, 'warn')
    assert len(warns) == 1, warns
    age = float(re.search(r'for ([0-9.]+) s', warns[0]).group(1))
    assert 0.3 < age < 0.5, warns       # 무장 시각 기준 (sim 시각 전체가 아님)


# ── 속도 안전장치: 순수 helper ───────────────────────────────────────────

def test_wheel_ground_speed(ad):
    assert ad.wheel_ground_speed([5.0, 5.0, 5.0, 5.0], [0.5] * 4) == 2.5
    # 후진 (음수 omega) 도 속력으로, 바퀴별 반경
    assert ad.wheel_ground_speed([-4.0, 4.0, 2.0, -2.0],
                                 [0.5, 0.5, 1.0, 1.0]) == pytest.approx(2.0)
    # array.array (bridge float64[] 의 파이썬 타입); 길이가 다르면 짧은 쪽까지
    assert ad.wheel_ground_speed(array.array('d', [2.0, 4.0, 9.0]),
                                 array.array('d', [1.0, 1.0])) == 3.0


@pytest.mark.parametrize('omega, radius', [
    ([], []), ([1.0, 1.0], []), ([float('nan'), 1.0], [0.5, 0.5]),
    ([1.0, 1.0], [0.5, 0.0]), ([1.0], [float('inf')]), ([1.0], [-0.5]),
])
def test_wheel_ground_speed_unusable(ad, omega, radius):
    assert ad.wheel_ground_speed(omega, radius) is None


def test_body_speed_and_stamp_seconds(ad):
    assert ad.body_speed(3.0, 4.0) == 5.0
    assert ad.body_speed(-2.0, 0.0) == 2.0          # 차체 twist: 후진도 속력
    assert ad.body_speed(float('nan'), 0.0) is None
    assert ad.body_speed(0.0, float('inf')) is None
    assert ad.stamp_seconds(12, 500_000_000) == 12.5
    assert ad.stamp_seconds(0, 0) is None             # stamp 미기입


# ── 속도 안전장치: 판정 (20 Hz sim tick, 0.05 s 잡음은 1 ns 여유로 흡수) ───

TICK = 0.05


def _drive(safety, t0, n, v_wheel, v_est=None, est_every=4, est_lag=0.12):
    """n tick 동안 update. v_wheel/v_est: 상수 또는 t -> 값. est 는 est_every tick 마다
    (5 Hz), stamp = t - est_lag 의 값을 늦게 받는다. v_est None = est 안 보냄.
    반환 [(t, event)]."""
    events = []
    for k in range(n):
        t = t0 + k * TICK
        if v_est is not None and k % est_every == 0:
            ve = v_est(t - est_lag) if callable(v_est) else v_est
            safety.on_est(t - est_lag, t, ve)
        vw = v_wheel(t) if callable(v_wheel) else v_wheel
        events.append((t, safety.update(t, vw)))
    return events


def _fired(events):
    return [(round(t, 3), e) for t, e in events if e is not None]


def test_speed_safety_overspeed_needs_more_than_hold(ad):
    S = ad.SpeedSafety
    s = S(3.1)                                        # 한계 3.1 + 0.5 = 3.6 m/s
    assert s.overspeed_limit == pytest.approx(3.6)
    # est 도 같은 속도 (불일치 없음): 처음 참 100.0 -> 0.30 s 는 아직, 0.35 s 에서 발동
    events = _drive(s, 100.0, 20, 3.7, v_est=3.7, est_every=1, est_lag=0.0)
    assert _fired(events) == [(100.35, S.TRIGGER)]
    assert s.active and s.reason == S.OVERSPEED and s.episodes == 1


def test_speed_safety_short_overspeed_spike_is_ignored(ad):
    S = ad.SpeedSafety
    s = S(3.1)
    # 0.30 s (7 tick, 첫 tick 기준 경과 0.30) 동안만 과속 -> 발동 안 함 ("> 0.3 s")
    spike = lambda t: 3.8 if t < 100.0 + 6 * TICK + 1e-6 else 3.0  # noqa: E731
    events = _drive(s, 100.0, 40, spike, v_est=3.0, est_every=1, est_lag=0.0)
    assert _fired(events) == [] and not s.active


def test_speed_safety_mismatch_needs_more_than_hold(ad):
    S = ad.SpeedSafety
    s = S(3.1)
    # est 는 신선하게 오지만 속도 0 (얼어붙음), 바퀴는 2 m/s: 1.0 s 는 아직, 1.05 s 에서 발동
    events = _drive(s, 50.0, 40, 2.0, v_est=0.0)
    assert _fired(events) == [(51.05, S.TRIGGER)]
    assert s.reason == S.MISMATCH
    # 차이가 정확히 한계 (1.0) 면 불일치 아님 (strict >)
    s2 = S(3.1)
    assert _fired(_drive(s2, 50.0, 60, 2.0, v_est=1.0)) == []


def test_speed_safety_est_stale_while_moving(ad):
    S = ad.SpeedSafety
    # est 가 50.0 (stamp) 이후 끊김, 바퀴 2 m/s: 1.0 s 까지는 신선, 1.05 s 에서 즉시 발동
    s = S(3.1)
    s.on_est(50.0, 50.0, 2.0)
    events = _drive(s, 50.0, 40, 2.0)
    assert _fired(events) == [(51.05, S.TRIGGER)] and s.reason == S.EST_STALE
    # 끊겨도 서 있거나 기어가면 (<= 0.3 m/s) 판단하지 않는다
    s = S(3.1)
    s.on_est(50.0, 50.0, 0.0)
    assert _fired(_drive(s, 50.0, 100, 0.3)) == []
    # est 가 한 번도 안 왔는데 바퀴가 구르면 첫 tick 에 발동
    s = S(3.1)
    assert _fired(_drive(s, 7.0, 3, 0.5)) == [(7.0, S.TRIGGER)]
    assert s.reason == S.EST_STALE
    # 불일치는 신선한 est 로만 판단: 마지막 est 가 2 m/s 인 채 끊기고 차는 0.2 m/s 로
    # 기어가면, 신선한 1.0 s 동안은 hold 미달, 그 뒤는 끊김 규칙 (0.3 m/s 이하) 소관 -> 없음
    s = S(3.1)
    s.on_est(50.0, 50.0, 2.0)
    assert _fired(_drive(s, 50.0, 60, 0.2)) == [] and not s.active


def test_speed_safety_latched_until_clear_for_clear_s(ad):
    S = ad.SpeedSafety
    s = S(3.1, fault_latch=False)   # 자동 해제 동작 자체 (기본값은 localization 실패 영구 래치)
    _drive(s, 10.0, 23, 2.0, v_est=0.0)              # 불일치 발동 (11.05)
    assert s.active and s.episodes == 1
    t = 10.0 + 23 * TICK                              # 11.15: 정지 (바퀴 0, est 0)
    # 2.0 s 연속 해소 뒤 해제. 중간에 한 tick 다시 구르면 (1.5 m/s vs est 0 = 불일치 raw)
    # 해제 타이머가 처음부터 (그 한 tick 으로 새 episode 가 되지는 않는다)
    flicker_t = t + 1.5
    wheel = lambda tt: 1.5 if abs(tt - flicker_t) < 1e-6 else 0.0  # noqa: E731
    fired = _fired(_drive(s, t, 120, wheel, v_est=0.0))
    assert fired == [(round(flicker_t + TICK + 2.0, 3), S.RELEASE)], fired
    assert not s.active and s.episodes == 1


def test_speed_safety_error_once_per_episode_and_new_episode(ad):
    S = ad.SpeedSafety
    s = S(3.1, fault_latch=False)
    events = _drive(s, 0.5, 200, 2.0, v_est=0.0)     # 10 s 내내 불일치
    assert [e for _, e in events if e is not None] == [S.TRIGGER]   # 한 번만
    # 정지 후 해제, 다시 폭주하면 새 episode
    t = 0.5 + 200 * TICK
    events = _drive(s, t, 60, 0.0, v_est=0.0)
    assert [e for _, e in events].count(S.RELEASE) == 1
    events = _drive(s, t + 60 * TICK, 40, 2.0, v_est=0.0)
    assert [e for _, e in events if e is not None] == [S.TRIGGER]
    assert s.episodes == 2


def test_speed_safety_clock_jump_resets(ad):
    S = ad.SpeedSafety
    s = S(3.1)
    _drive(s, 300.0, 30, 2.0, v_est=0.0)
    assert s.active
    # CARLA 재시작: sim 시각이 뒤로 -> 래치·est 샘플 초기화 (episode 수는 유지)
    assert s.update(5.0, 0.0) is None
    assert not s.active and s.est_t is None and s.episodes == 1


def test_speed_safety_est_sample_time(ad):
    s = ad.SpeedSafety(3.1)
    assert s.on_est(20.0, 20.1, 1.0) and s.est_t == 20.0      # stamp 기준
    assert s.on_est(None, 20.2, 1.0) and s.est_t == 20.2      # stamp 미기입 -> 수신 시각
    assert s.on_est(25.0, 20.3, 1.0) and s.est_t == 20.3      # 미래 stamp (> timeout) -> 수신
    assert s.on_est(21.0, 20.4, 1.0) and s.est_t == 21.0      # timeout 안의 미래는 stamp
    assert s.on_est(30.0, None, 1.0) and s.est_t == 30.0      # 첫 /clock 전: stamp
    assert not s.on_est(None, None, 1.0) and s.est_t == 30.0  # 시각 모름 -> 무시
    assert not s.on_est(31.0, 31.0, float('nan'))


@pytest.mark.parametrize('kwargs', [
    dict(v_max=0.0), dict(v_max=float('nan')), dict(v_max=3.1, overspeed_margin=-0.1),
    dict(v_max=3.1, mismatch_mps=0.0), dict(v_max=3.1, est_timeout_s=0.0),
    dict(v_max=3.1, mismatch_hold_s=float('inf')), dict(v_max=3.1, clear_s=-1.0),
])
def test_speed_safety_rejects_invalid_params(ad, kwargs):
    with pytest.raises(ValueError):
        ad.SpeedSafety(**kwargs)


def test_speed_safety_normal_driving_does_not_trigger(ad):
    # 정상 주행: est 0.3 s 지연·5 Hz. 1.5 m/s^2 출발 -> 직선에서 v_max 3.1 까지 ->
    # 2.17 m/s 로 R 4 m 급회전 (역상, 축거 2.5 m: 바퀴 접지점 속력 = 중심 x sqrt(1 + (L/2R)^2)
    # = 1.05) -> 4 m/s^2 급제동 -> 정지. 발동하면 안 된다.
    S = ad.SpeedSafety
    turn = math.sqrt(1.0 + (2.5 / (2.0 * 4.0)) ** 2)

    def v_center(t):
        if t < 3.1 / 1.5:
            return max(0.0, 1.5 * t)                  # 0 -> 3.1
        if t < 5.0:
            return 3.1
        if t < 12.0:
            return max(2.17, 3.1 - 1.5 * (t - 5.0))   # 회전 전 감속
        return max(0.0, 2.17 - 4.0 * (t - 12.0))      # 급제동

    def v_wheel(t):
        return v_center(t) * (turn if 7.0 <= t < 12.0 else 1.0)

    s = S(3.1)
    events = _drive(s, 0.0, 400, v_wheel, v_est=lambda t: v_center(t),
                    est_lag=0.3)
    assert _fired(events) == [] and not s.active
    assert max(v_wheel(k * TICK) for k in range(400)) < s.overspeed_limit


def test_speed_safety_carla_runaway_trace(ad):
    """CARLA r7 형 폭주 (2026-10-14): 2.2 m/s 순항 중 지도 범위를 벗어나 est 속도가 4 s 에
    걸쳐 0 으로 떨어지고 그대로 얼어붙음 (5 Hz, 신선). 플래너는 '서 있다' 고 보고
    가속 -> 실제 기록은 +0.36 m/s^2 로 8.25 m/s 까지 폭주·충돌 (t = 305 s).
    안전장치 + 단순 종방향 모델 (제동 2 m/s^2, 해제 뒤 정지 출발 가속 0.45 m/s^2) 폐루프."""
    S = ad.SpeedSafety
    s = S(3.1)
    t0 = 266.0

    def v_est(t):
        return max(0.0, 2.0 * (1.0 - (t - t0) / 4.0))

    v, launched_from_rest = 2.2, False
    log, peaks, peak = [], [], 0.0
    for k in range(int(60.0 / TICK)):
        t = t0 + k * TICK
        if k % 4 == 0:
            s.on_est(t - 0.12, t, v_est(t - 0.12))
        ev = s.update(t, v)
        if ev is not None:
            log.append((round(t, 2), ev, round(v, 2)))
        if ev == S.TRIGGER:
            peaks.append(v)
        if s.active:
            v = max(0.0, v - 2.0 * TICK)
            launched_from_rest = v == 0.0 or launched_from_rest
        else:
            v += (0.45 if launched_from_rest else 0.36) * TICK
        peak = max(peak, v)
    first_t, first_ev, first_v = log[0]
    # 기본값 (fault_latch): localization 실패 계열은 재시작 전까지 유지 -> episode 1 개, 해제 없음
    assert first_ev == S.TRIGGER and s.episodes == 1
    # 첫 발동: 불일치 규칙, 기록 런의 8.25 m/s 대신 ~3 m/s 에서 (과속 규칙 3.6 보다 먼저)
    assert 268.0 < first_t < 270.0 and first_v < 3.3
    assert peak < 3.3                                  # 60 s 내내 3.3 m/s 미만
    triggers = [e for e in log if e[1] == S.TRIGGER]
    releases = [e for e in log if e[1] == S.RELEASE]
    assert len(triggers) == 1 and releases == [], (triggers, releases)
    assert s.active and v == 0.0                       # 정지 유지 (다시 튀어나가지 않음)


@pytest.mark.parametrize('mode', ['on', 'off'])
def test_node_speed_safety_runaway(ad, mode):
    """노드 수준 회귀: est 가 속도 0 으로 얼어붙은 채 명령이 계속 신선한 폭주 (CARLA r7)."""
    enabled = mode == 'on'
    core = ad.AdapterCore(ad.AdapterParams(summary_period_s=0.0, v_max=3.1,
                                           speed_safety_enable=enabled),
                          use_sim_time=True)
    sent, errors, warns = [], [], []

    def record(c):
        sent.append((round(c.throttle, 3), c.brake, c.hand_brake, round(c.steer, 4)))

    def drain():
        for level, text in core.take_logs():
            if level == 'error':
                errors.append(text)
            elif level == 'warn':
                warns.append(text)

    steer = round(ad.normalized_steer(0.05, core.delta_f_max), 4)
    PASS, HOLD = (0.75, 0.0, False, steer), (0.0, 1.0, False, steer)
    # r7 형: 2.2 m/s 순항 중 est 가 속도 0 으로 얼어붙음 (5 Hz 로 계속 신선), 플래너·제어 체인은
    # 계속 throttle 0.75 -> 바퀴 속도 +0.36 m/s^2. 발동 뒤 제동 2 m/s^2, 해제 뒤 정지 출발.
    v, triggers, releases, peak = 2.2, [], [], 0.0
    for k in range(400):                              # 20 s, 20 Hz
        t = 266.0 + 0.05 * k
        now = ad.clock_seconds(_ns(t))
        if k % 4 == 0:
            stamp = _ns(t - 0.12)
            core.on_est_odometry(2.2 if t < 266.5 else 0.0, 0.0,
                                 stamp // 10**9, stamp % 10**9, now)
        n0, active0 = len(sent), core.safety.active
        c = core.on_wheel_odometry([v / 0.5] * 4, [0.5] * 4, now)
        if c is not None:
            record(c)
        if core.safety.active and not active0:        # 발동 tick: 바로 제동 1 회
            triggers.append((round(t, 2), round(v, 2)))
            assert len(sent) == n0 + 1 and sent[-1] == HOLD, sent[n0:]
        if active0 and not core.safety.active:
            releases.append(round(t, 2))
        record(core.on_actuator(0.05, 0.0, 0.75, 0.0, False, now))
        drain()
        if not enabled:
            assert sent[-1] == PASS, sent[-1]
        else:
            # 래치 중 명령은 throttle 0 / brake 1 로 덮어쓰고 조향은 명령값 그대로
            assert sent[-1] == (HOLD if core.safety.active else PASS), (t, sent[-1])
        if core.safety.active:
            v = max(0.0, v - 2.0 * 0.05)
        else:
            v += (0.36 if not releases else 0.45) * 0.05
        peak = max(peak, v)
    if not enabled:
        assert not triggers and not errors and not warns, (triggers, errors, warns)
        assert peak > 8.0                             # 안전장치 없으면 폭주
    else:
        # 첫 발동: est 0 첫 샘플 (266.6) 부터 불일치 1.05 s -> 267.65 s, ~2.8 m/s
        assert triggers[0][0] == 267.65 and triggers[0][1] < 3.0, triggers
        # 기본값 (localization_fault_latch): 발동 1 회, 재시작 전까지 해제 없음
        assert len(errors) == len(triggers) == 1, (errors, triggers)
        assert 'SPEED SAFETY' in errors[0] and 'est 0.00 m/s' in errors[0], errors[0]
        released = [w for w in warns if 'speed safety released' in w]
        assert released == [] and releases == [], (warns, releases)
        assert peak < 3.0, peak


def test_speed_safety_localization_fault_latches_until_restart(ad):
    """기본값: 불일치(est 얼음)로 걸리면 정지해도 풀리지 않는다 (정지 → 출발 → 재발동 반복 방지)."""
    S = ad.SpeedSafety
    s = S(3.1)
    _drive(s, 10.0, 23, 2.0, v_est=0.0)              # 불일치 발동
    assert s.active and s.reason == S.MISMATCH
    t = 10.0 + 23 * TICK
    fired = _fired(_drive(s, t, 400, 0.0, v_est=0.0))  # 20 s 정지
    assert fired == [] and s.active
    # CARLA 재시작 (시각 역행) 에서만 초기화
    assert s.update(5.0, 0.0) is None and not s.active


def test_speed_safety_stale_before_the_first_est_is_not_latched(ad):
    """급경사 출발: 위치추정이 뜨기 전에 차가 굴러 EST_STALE 이 걸려도 (고장이 아님) 잡아 두기만 하고,
    est 가 들어와 2 s 조용하면 풀린다 (2026-12-01: 영원히 latch 돼 스택이 출발 못 함)."""
    S = ad.SpeedSafety
    s = S(3.1)
    assert _fired(_drive(s, 7.0, 3, 0.9)) == [(7.0, S.TRIGGER)] and s.reason == S.EST_STALE
    ev = _drive(s, 7.15, 20, 0.0)                    # 브레이크로 정지, est 아직 없음
    t = 7.15 + 20 * TICK
    ev = _drive(s, t, 60, 0.0, v_est=0.0)            # est 시작, 정지 상태
    assert S.RELEASE in [e for _, e in ev] and not s.active
    # est 가 한 번 온 뒤의 끊김은 예전처럼 latch
    s = S(3.1)
    s.on_est(50.0, 50.0, 2.0)
    _drive(s, 50.0, 40, 2.0)
    assert s.active and s.reason == S.EST_STALE
    assert _fired(_drive(s, 52.0, 400, 0.0, v_est=0.0)) == [] and s.active


def test_speed_safety_overspeed_still_auto_releases_by_default(ad):
    S = ad.SpeedSafety
    s = S(3.1)
    s.on_est(0.0, 0.0, 4.0)
    ev = _drive(s, 0.05, 10, 4.0, v_est=4.0)          # 과속 (est 와 일치)
    assert S.TRIGGER in [e for _, e in ev] and s.reason == S.OVERSPEED
    t = 0.05 + 10 * TICK
    s.on_est(t, t, 0.0)
    ev = _drive(s, t, 60, 0.0, v_est=0.0)
    assert S.RELEASE in [e for _, e in ev] and not s.active
