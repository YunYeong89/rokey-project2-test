import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gait_metrics import GaitRecorder, TOTAL_S, format_table, mean_summary, phase_at  # noqa: E402


def test_phase_schedule():
    assert phase_at(0.0) == ("stop", (0.0, 0.0, 0.0))
    assert phase_at(10.0) == ("straight", (0.5, 0.0, 0.0))
    assert phase_at(32.0)[0] == "pause"
    assert phase_at(40.0) == ("turn", (0.0, 0.0, 0.5))
    assert phase_at(104.9)[0] == "idle"
    assert phase_at(TOTAL_S)[0] == "done"
    assert TOTAL_S == 105.0


def _simulate(veer_rad=0.0, v=0.5, w=0.5, idle_drift=0.0):
    """이상적인 로봇: ② 에서 v 로 veer 방향으로, ④ 에서 w 로 돈다, ⑤ 에서 x 로 idle_drift 만큼 밀린다."""
    r = GaitRecorder("r0")
    x = y = yaw = 0.0
    dt = 0.02
    t = 0.0
    while t < TOTAL_S:
        name, cmd = phase_at(t)
        vx = wz = 0.0
        if name == "straight":
            vx = v
            x += v * math.cos(veer_rad) * dt
            y += v * math.sin(veer_rad) * dt
        elif name == "turn":
            wz = w
            yaw += w * dt
        elif name == "idle":
            x += idle_drift / 60.0 * dt
        r.add(t, x, y, yaw, vx, 0.0, wz, 0.32)
        r.add_slip(t, [0.01] * 4, [30.0, 30.0, 0.0, 0.0], dt)
        t += dt
    return r


def test_ideal_robot_metrics():
    s = _simulate().summary()
    assert s["straight_v"] == pytest.approx(0.5)
    assert s["straight_err"] == pytest.approx(0.0, abs=1e-9)
    assert s["veer_deg"] == pytest.approx(0.0, abs=1e-6)
    assert s["straight_dist"] == pytest.approx(10.0, abs=0.05)
    assert s["turn_ratio"] == pytest.approx(1.0, abs=1e-6)
    assert s["idle_drift_m"] == pytest.approx(0.0)
    assert s["falls"] == 0


def test_veer_and_drift_and_slow_turn():
    s = _simulate(veer_rad=math.radians(10.0), w=0.25, idle_drift=0.6).summary()
    assert s["veer_deg"] == pytest.approx(10.0, abs=0.01)
    assert s["turn_ratio"] == pytest.approx(0.5, abs=1e-6)
    assert s["idle_drift_m"] == pytest.approx(0.6, abs=0.01)


def test_slip_only_counts_stance_feet():
    s = _simulate().summary()
    # 디딤 발 2 개 x 0.01 m/s x 20 s (②) / 4 발 / 10 m
    assert s["slip_m_per_m"] == pytest.approx(2 * 0.01 * 20 / 4 / 10.0, rel=0.02)


def test_mean_and_table():
    a, b = _simulate().summary(), _simulate(w=0.25).summary()
    m = mean_summary([a, b])
    assert m["turn_ratio"] == pytest.approx(0.75, abs=1e-6)
    t = format_table([("flat", m)])
    assert "| flat |" in t and "0.75" in t


def test_slip_accepts_bool_stance():
    r = GaitRecorder("b")
    r.add_slip(12.0, [0.1, 0.1], [True, False], 0.02)
    assert r.slip["straight"] == pytest.approx(0.002)
