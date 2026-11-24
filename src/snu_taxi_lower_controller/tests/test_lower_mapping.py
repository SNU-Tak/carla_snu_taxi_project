"""lower_mapping 오프라인 테스트 (ROS·CARLA 불필요).

기준: lower_mapping.hpp 머리말의 식 (실측 페달 맵 역변환, 감대, 정지 유지, 속도 미상 시 제동,
  정지 명령, 로드 시 파라미터 검사).
  (1) 작은 합성 페달 맵으로 손계산한 값 (float32 정밀도 안에서),
  (2) 같은 식을 numpy float32 로 옮긴 참조 구현과 비트 단위 비교 (합성 표 + 런타임 zoox 표).

실행: colcon test --packages-select snu_taxi_lower_controller
      (직접: PYTHONPATH=<ws>/build/snu_taxi_lower_controller python3 -m pytest -q tests/test_lower_mapping.py)
"""

import math
import os
import random

import pytest

# lower_mapping = the test-only binding of the C++ mapping (build dir on
# PYTHONPATH, CMakeLists ament_add_pytest_test)
from lower_mapping import (
    PedalMapParams, accel_to_pedals, clampf, f32, map_command, sanitize_params,
    speed_from_twist)

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', '..', 'snu_taxi_bringup', 'config')
TOL = 1e-6   # 손계산 (실수) vs float32 계산

# 작은 합성 표: 속도 0·10 m/s, 엑셀 0/0.5/1, 브레이크 0.5/1.
# a_max 1.5, 브레이크 감대 0.12, 정지 유지 0.1 (런타임 값과 무관한 손계산용 값)
TABLE = dict(pedal_map_speeds=[0.0, 10.0],
             pedal_map_throttle=[0.0, 0.5, 1.0],
             pedal_map_throttle_accel=[0.0, 1.0, 2.0, -0.1, 0.4, 0.9],
             pedal_map_brake=[0.5, 1.0],
             pedal_map_brake_accel=[-1.0, -2.0, -1.1, -2.1])


def mapped(**kwargs):
    base = dict(TABLE, a_max=1.5, control_throttle_max=1.0, control_brake_max=1.0,
                control_brake_deadband=0.12, control_stop_hold_brake=0.1)
    base.update(kwargs)
    return sanitize_params(PedalMapParams(**base))


M = mapped()


def _runtime_pedal_map():
    """pedal_map_zoox.yaml 의 pedal_map 섹션 (없으면 skip)."""
    path = os.path.join(CONFIG, 'pedal_map_zoox.yaml')
    if not os.path.isfile(path):
        pytest.skip('pedal_map_zoox.yaml not found next to this package')
    yaml = pytest.importorskip('yaml')
    with open(path) as handle:
        return yaml.safe_load(handle)['pedal_map']


def _runtime_params():
    rt = _runtime_pedal_map()
    return sanitize_params(PedalMapParams(
        control_accel_deadband=float(rt['control_accel_deadband']),
        control_brake_deadband=float(rt['control_brake_deadband']),
        control_stop_hold_brake=float(rt['control_stop_hold_brake']),
        control_throttle_max=float(rt['control_throttle_max']),
        control_brake_max=float(rt['control_brake_max']),
        pedal_map_speeds=[float(x) for x in rt['control_pedal_map_speeds']],
        pedal_map_throttle=[float(x) for x in rt['control_pedal_map_throttle']],
        pedal_map_throttle_accel=[float(x) for x in rt['control_pedal_map_throttle_accel']],
        pedal_map_brake=[float(x) for x in rt['control_pedal_map_brake']],
        pedal_map_brake_accel=[float(x) for x in rt['control_pedal_map_brake_accel']]))


# ── 기본값 = 현재 런타임 값 ──────────────────────────────────────────────

def test_defaults_are_current_runtime_values():
    d = PedalMapParams()
    assert d.a_max == 8.0   # 체인 a_max (launch _SHARED_A_MAX)
    rt = _runtime_pedal_map()
    for key in ('control_accel_deadband', 'control_throttle_max', 'control_brake_max',
                'control_brake_deadband', 'control_stop_hold_brake'):
        assert getattr(d, key) == pytest.approx(float(rt[key])), (
            f'PedalMapParams.{key} default drifted from pedal_map_zoox.yaml (the launch '
            'passes the value explicitly, so only standalone runs are affected)')


def test_table_is_required():
    with pytest.raises(ValueError, match='control_pedal_map'):
        sanitize_params(PedalMapParams())


# ── 손계산 표 (합성 페달 맵) ─────────────────────────────────────────────

@pytest.mark.parametrize('a, v, thr, brk', [
    (1.0, 0.0, 0.5, 0.0),          # 속도 0 행 [0, 1, 2]: 1.0 → 0.5
    (0.5, 5.0, 0.3666667, 0.0),    # 행 [-0.05, 0.7, 1.45]: (0.5 + 0.05) / 0.75 · 0.5
    (5.0, 0.0, 0.75, 0.0),         # a 는 a_max 1.5 로 먼저 잘림: [1, 2] 구간 → 0.75
    (-0.05, 0.0, 0.0, 0.0),        # 관성 주행 띠 (a0 - 0.12 < a < a0 + 0.01)
    (0.01, 0.0, 0.0, 0.0),         # a0 + deadband 경계: strict > 아님
    (-0.12, 0.0, 0.0, 0.0),        # a0 - brake band 경계: strict < 아님
    (-1.5, 0.0, 0.0, 0.75),        # (0, 0)-(0.5, -1)-(1, -2): -1.5 → 0.75
    (-0.6, 10.0, 0.0, 0.25),       # 10 m/s: a0 = -0.1, (0.5, -1.1): t = 0.5 → 0.25
    (-0.6, 20.0, 0.0, 0.25),       # 표 끝 너머 속도: 마지막 행
    (1.0, -1.0, 0.5, 0.0),         # 음수 속도: 0 행
])
def test_hand_computed_pedal_map(a, v, thr, brk):
    t, b = accel_to_pedals(a, M, v)
    assert t == pytest.approx(thr, abs=TOL)
    assert b == pytest.approx(brk, abs=TOL)


def test_pedal_map_extends_the_last_segment():
    # a_max 5: 표 끝 (2.0) 너머 2.5 → 마지막 구간 연장 1.25 → throttle_max 1.0 / 0.9
    assert accel_to_pedals(2.5, mapped(a_max=5.0), 0.0) == (1.0, 0.0)
    t, b = accel_to_pedals(2.5, mapped(a_max=5.0, control_throttle_max=0.9), 0.0)
    assert t == pytest.approx(0.9) and b == 0.0
    # 브레이크도 마지막 구간 연장 후 brake_max 로 잘림
    assert accel_to_pedals(-2.5, mapped(a_max=5.0, control_brake_max=0.6), 0.0) == (
        0.0, f32(0.6))


def test_brake_band_never_narrower_than_deadband():
    p = mapped(control_accel_deadband=0.2, control_brake_deadband=0.05)
    assert accel_to_pedals(-0.15, p, 0.0) == (0.0, 0.0)          # band = deadband 0.2
    assert accel_to_pedals(-0.3, p, 0.0)[1] == pytest.approx(0.15, abs=TOL)


def test_speed_unknown_holds_the_car():
    # 첫 odometry 전: throttle 0, 정지 유지 brake (끄면 brake_max)
    for a in (-3.0, -0.05, 0.0, 0.5, 1.4):
        assert accel_to_pedals(a, M, None) == (0.0, f32(0.1))
        assert accel_to_pedals(a, M, float('nan')) == (0.0, f32(0.1))
    p = mapped(control_stop_hold_brake=0.0, control_brake_max=0.6)
    assert accel_to_pedals(0.5, p, None) == (0.0, f32(0.6))
    sp = map_command(0.1, -0.1, 1.0, False, False, None, M, 3.0)
    assert (sp.throttle, sp.brake, sp.hand_brake) == (0.0, f32(0.1), False)


def test_stop_hold():
    # 목표속도 ~0 이고 저속: 관성 구간이어도 브레이크 유지, 스로틀 0
    assert accel_to_pedals(-0.05, M, 0.2, 0.0) == (0.0, f32(0.1))
    assert accel_to_pedals(0.3, M, 0.2, 0.0) == (0.0, f32(0.1))
    # 더 센 제동 요구는 그대로: 0.2 m/s 행 브레이크 [-1.002, -2.002], a0 = -0.002
    assert accel_to_pedals(-1.0, M, 0.2, 0.0)[1] == pytest.approx(0.499, abs=1e-5)
    # 목표속도가 있거나 빠르면 유지 안 함
    assert accel_to_pedals(-0.05, M, 0.2, 0.2) == (0.0, 0.0)
    assert accel_to_pedals(-0.05, M, 0.6, 0.0) == (0.0, 0.0)
    # 목표를 모르면 (None) 유지 안 함
    assert accel_to_pedals(-0.05, M, 0.2, None) == (0.0, 0.0)
    # 0 = 끔
    assert accel_to_pedals(-0.05, mapped(control_stop_hold_brake=0.0), 0.2, 0.0) == (0.0, 0.0)
    # map_command 가 v_target 을 넘긴다
    sp = map_command(0.0, 0.0, -0.05, False, False, 0.1, M, 0.0)
    assert (sp.throttle, sp.brake) == (0.0, f32(0.1))


# ── 로드 시 검사·보정 (sanitize_params) ─────────────────────────────────

def test_sanitize_clamps_and_rounds():
    p = mapped(control_accel_deadband=-0.5, control_throttle_max=1.5,
               control_brake_max=-0.2, control_brake_deadband=-0.3,
               control_stop_hold_brake=1.7)
    assert p.control_accel_deadband == 0.0
    assert p.control_throttle_max == 1.0 and p.control_brake_max == 0.0
    assert p.control_brake_deadband == 0.0 and p.control_stop_hold_brake == 1.0
    assert mapped(control_stop_hold_brake=-0.2).control_stop_hold_brake == 0.0
    # (float) 캐스트: 저장값은 float32 로 표현 가능한 값 (표 포함)
    assert M.control_accel_deadband == f32(0.01) != 0.01
    assert M.pedal_map_brake_accel[2] == f32(-1.1)
    assert sanitize_params(M) == M   # idempotent


@pytest.mark.parametrize('kwargs', [
    {'a_max': 0.0}, {'a_max': -1.0}, {'a_max': float('nan')},
    {'a_max': 1e-50},                       # float32 로 0 -> a_max > 0 아님
    {'control_throttle_max': float('inf')}, {'control_brake_deadband': float('nan')},
    {'control_brake_max': 1e39},            # float32 범위 밖
    {'control_brake_max': True}, {'control_throttle_max': '1.0'},
])
def test_sanitize_rejects_invalid(kwargs):
    with pytest.raises(ValueError):
        mapped(**kwargs)


@pytest.mark.parametrize('kwargs', [
    {'pedal_map_throttle_accel': [0.0, 1.0]},                    # 크기 불일치
    {'pedal_map_throttle': [0.1, 0.5, 1.0]},                     # 첫 칸이 0 아님
    {'pedal_map_speeds': [10.0, 0.0]},                           # 속도 역순
    {'pedal_map_brake': [0.0, 1.0]},                             # 브레이크 0 칸
    {'pedal_map_brake_accel': [-1.0, float('nan'), -1.1, -2.1]},  # 비유한 값
    {'pedal_map_throttle': [0.0], 'pedal_map_throttle_accel': [0.0, -0.1]},  # 엑셀 1 칸
])
def test_malformed_pedal_map_is_rejected(kwargs):
    with pytest.raises(ValueError, match='control_pedal_map'):
        mapped(**kwargs)


# ── 정지 / 주행 / 비유한 입력 ────────────────────────────────────────────

def test_stop_request_is_full_brake():
    sp = map_command(0.12, -0.07, 1.5, True, True, 0.0, M)
    assert (sp.throttle, sp.brake, sp.hand_brake) == (0.0, 1.0, True)
    assert (sp.delta_f, sp.delta_r) == (0.12, -0.07)    # 조향 = 명령값
    p = mapped(control_brake_max=0.6)
    sp = map_command(0.0, 0.0, -1.5, True, False, 2.0, p)
    assert (sp.throttle, sp.brake, sp.hand_brake) == (0.0, 1.0, False)
    # brake 1 은 brake_max (0.6) 와 무관, 속도를 몰라도 같음
    assert p.control_brake_max < 1.0 and sp.brake == 1.0
    assert map_command(0.0, 0.0, 0.5, True, False, None, p).brake == 1.0


def test_stop_request_survives_non_finite_values():
    nan = float('nan')
    sp = map_command(nan, 0.05, nan, True, True, None, M)
    assert (sp.delta_f, sp.delta_r, sp.throttle, sp.brake) == (0.0, 0.05, 0.0, 1.0)


def test_drive_never_sets_hand_brake():
    sp = map_command(0.1, -0.1, 1.0, False, True, 0.0, M)
    assert sp.hand_brake is False
    assert (sp.throttle, sp.brake) == (pytest.approx(0.5, abs=TOL), 0.0)


@pytest.mark.parametrize('df, dr, a', [
    (float('nan'), 0.0, 0.0), (0.0, float('inf'), 0.0),
    (0.0, 0.0, float('nan')), (0.0, 0.0, float('inf')),
    (0.0, 0.0, -float('inf')),
])
def test_non_finite_drive_command_is_dropped(df, dr, a):
    assert map_command(df, dr, a, False, False, 1.0, M) is None


def test_steering_passes_through_bit_exact():
    rng = random.Random(7)
    for _ in range(1000):
        df = rng.uniform(-1.2, 1.2)
        dr = rng.uniform(-1.2, 1.2)
        sp = map_command(df, dr, rng.uniform(-3, 3), False, False, rng.uniform(0, 3), M)
        assert sp.delta_f == df and sp.delta_r == dr   # 클램프 없음 (어댑터 몫)


def test_clampf_semantics_match_cpp():
    assert clampf(0.5, 0.0, 1.0) == 0.5
    assert clampf(-1.0, 0.0, 1.0) == 0.0
    assert clampf(2.0, 0.0, 1.0) == 1.0
    assert clampf(0.5, 1.0, 0.0) == 1.0          # lo > hi -> lo (std::max(lo, ...))
    assert clampf(float('nan'), 0.0, 1.0) == 1.0  # NaN -> hi (그래서 NaN 은 미리 거른다)


def test_f32_rounding():
    assert f32(0.01) == 0.009999999776482582
    assert f32(0.2) == 0.20000000298023224
    assert f32(1.5) == 1.5
    assert f32(1e39) == math.inf and f32(-1e39) == -math.inf
    assert math.isnan(f32(float('nan')))


def test_speed_from_twist_bit_exact_vs_float32():
    np = pytest.importorskip('numpy')
    rng = random.Random(3)
    for _ in range(20000):
        vx = rng.uniform(-4.0, 4.0)
        vy = rng.uniform(-1.0, 1.0)
        x, y = np.float32(vx), np.float32(vy)
        ref = float(np.sqrt(x * x + y * y))
        assert speed_from_twist(vx, vy) == ref
    assert speed_from_twist(3.0, 4.0) == 5.0


# ── numpy float32 참조 구현과 비트 단위 비교 ─────────────────────────────

def _ref_pedals(np, a_cmd, v, p, v_target):
    """lower_mapping.hpp 의 주행 명령 종방향 식을 float32 연산 순서 그대로."""
    f = np.float32

    def clamp32(value, lower, upper):
        return max(lower, min(upper, value))

    def row(speeds, table, ncol, vv):
        nv = len(speeds)
        i0 = i1 = 0
        w = f(0.0)
        if vv >= speeds[-1]:
            i0 = i1 = nv - 1
        elif vv > speeds[0]:
            while i1 < nv and speeds[i1] < vv:
                i1 += 1
            i0 = i1 - 1
            w = (vv - speeds[i0]) / max(f(1e-6), speeds[i1] - speeds[i0])
        return [(f(1.0) - w) * table[i0 * ncol + c] + w * table[i1 * ncol + c]
                for c in range(ncol)]

    def invert(xs, ys, y, sign):
        n = len(xs)
        if n == 1 or sign * (y - ys[0]) <= f(0.0):
            return xs[0]
        i = 1
        while i < n - 1 and sign * (y - ys[i]) > f(0.0):
            i += 1
        dy = ys[i] - ys[i - 1]
        t = (y - ys[i - 1]) / dy if abs(dy) > f(1e-6) else f(1.0)
        return xs[i - 1] + t * (xs[i] - xs[i - 1])

    a_max = f(p.a_max)
    a = clamp32(f(a_cmd), -a_max, a_max)
    hold = f(p.control_stop_hold_brake)
    thr = brk = f(0.0)
    known = v is not None and math.isfinite(v)
    if known:
        vv = max(f(0.0), f(v))
        speeds = [f(x) for x in p.pedal_map_speeds]
        tg = [f(x) for x in p.pedal_map_throttle]
        bg = [f(x) for x in p.pedal_map_brake]
        trow = row(speeds, [f(x) for x in p.pedal_map_throttle_accel], len(tg), vv)
        for i in range(1, len(tg)):
            trow[i] = max(trow[i], trow[i - 1] + f(1e-4))
        a0 = trow[0]
        band = f(p.control_accel_deadband)
        brake_band = max(band, f(p.control_brake_deadband))
        if a > a0 + band:
            thr = clamp32(invert(tg, trow, a, f(1.0)), f(0.0), f(p.control_throttle_max))
        elif a < a0 - brake_band:
            brow = row(speeds, [f(x) for x in p.pedal_map_brake_accel], len(bg), vv)
            bx, by = [f(0.0)], [a0]
            for i in range(len(bg)):
                bx.append(bg[i])
                by.append(min(brow[i], by[i] - f(1e-4)))
            brk = clamp32(invert(bx, by, a, f(-1.0)), f(0.0), f(p.control_brake_max))
    else:
        brk = hold if hold > f(0.0) else f(p.control_brake_max)
    if hold > f(0.0) and v_target is not None and f(v_target) < f(0.05):
        if not known or f(v) < f(0.5):
            thr = f(0.0)
            brk = max(brk, hold)
    return float(thr), float(brk)


def _sweep(np, params, speeds):
    grid = [float(a) for a in np.linspace(-9.0, 9.0, 1801).astype(np.float32)]
    rng = random.Random(11)
    floats64 = [rng.uniform(-3.0, 3.0) for _ in range(800)]   # float64 입력
    targets = [None, 0.0, float(np.nextafter(np.float32(0.05), np.float32(0))),
               float(np.float32(0.05)), 2.17]
    mismatches = []
    for a in grid + floats64:
        for v in speeds:
            for vt in targets:
                ref = _ref_pedals(np, a, v, params, vt)
                got = accel_to_pedals(a, params, v, vt)
                if got != ref:
                    mismatches.append((a, v, vt, got, ref))
    return mismatches


@pytest.mark.parametrize('params', [
    M,
    mapped(control_accel_deadband=0.2, control_brake_deadband=0.05,
           control_throttle_max=0.9, control_brake_max=0.45),
    mapped(a_max=8.0, control_stop_hold_brake=0.0),
])
def test_bit_exact_vs_float32_reference_synthetic(params):
    np = pytest.importorskip('numpy')
    speeds = [None, 0.0, 0.2, 0.49, 0.5, 3.3, 9.999, 10.0, 12.0]
    mismatches = _sweep(np, params, speeds)
    assert not mismatches, mismatches[:5]


def test_bit_exact_vs_float32_reference_runtime_table():
    np = pytest.importorskip('numpy')
    params = _runtime_params()
    speeds = [None, 0.0, 0.3, 1.5, 1.75, 2.0, 4.4, 7.9, 9.0, 11.0]
    mismatches = _sweep(np, params, speeds)
    assert not mismatches, mismatches[:5]


def test_runtime_pedal_map_table():
    p = _runtime_params()
    rt = _runtime_pedal_map()
    # the table's own 8 m/s row, 0.30 throttle cell: inverting it gives that throttle back
    i = [float(x) for x in rt['control_pedal_map_speeds']].index(8.0)
    grid = [float(x) for x in rt['control_pedal_map_throttle']]
    row = rt['control_pedal_map_throttle_accel'][i * len(grid):(i + 1) * len(grid)]
    t, b = accel_to_pedals(float(row[grid.index(0.30)]), p, 8.0)
    assert t == pytest.approx(0.30, abs=1e-4) and b == 0.0
