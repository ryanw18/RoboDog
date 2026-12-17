"""Offline checks of the disturbance observer and admittance controller (no ROS)."""
import math

import pytest

from robodog_control.admittance import Admittance, AdmittanceParams, deadband
from robodog_control.dob import DobParams, HandleForceDOB, WheelDOB

P = DobParams(J=8.7e-3, b=0.01, g=25.0)
DT = 0.005


def plant_current(J, b, Kt, w, wdot, tau_h):
    """Current that makes J*wdot = Kt*i - b*w + tau_h exactly true."""
    return (J * wdot + b * w - tau_h) / Kt


def run_wheel(p_model, J_true, tau_h_fn, w_fn, wdot_fn, T=2.0):
    dob, out = WheelDOB(p_model), []
    for k in range(int(T / DT)):
        t = k * DT
        i = plant_current(J_true, p_model.b, p_model.Kt, w_fn(t), wdot_fn(t), tau_h_fn(t))
        out.append((t, dob.update(i, w_fn(t), DT), tau_h_fn(t)))
    return out


def test_static_load_is_exact():
    # Robot held still, 5 N backward pull -> -0.0825 N m per wheel
    out = run_wheel(P, P.J, lambda t: -0.0825, lambda t: 0.0, lambda t: 0.0)
    assert out[-1][1] == pytest.approx(-0.0825, abs=1e-6)


def test_step_is_first_order_lag():
    # Exact model: the estimate of a step is 1 - exp(-g t), even while the wheel accelerates
    t0 = 0.5
    out = run_wheel(P, P.J, lambda t: 0.05 if t >= t0 else 0.0,
                    lambda t: 3.0 * math.sin(2 * t), lambda t: 6.0 * math.cos(2 * t))
    for t, est, _ in out:
        if t >= t0 + 0.05:
            expect = 0.05 * (1 - math.exp(-P.g * (t - t0)))
            assert est == pytest.approx(expect, abs=2e-3)


def test_inertia_error_shows_as_phantom_force_when_accelerating():
    # J model 20 % high, no load, constant wheel acceleration -> estimate = dJ * wdot (> 0)
    wdot = 4.0
    out = run_wheel(P, P.J / 1.2, lambda t: 0.0, lambda t: wdot * t, lambda t: wdot)
    dJ = P.J - P.J / 1.2
    assert out[-1][1] == pytest.approx(dJ * wdot, rel=0.02)


def test_two_wheels_force_and_yaw():
    dob = HandleForceDOB(P)
    r, sep, F, Mz = P.r, P.sep, -6.0, 0.8
    tl, tr = r * (F / 2 - Mz / sep), r * (F / 2 + Mz / sep)   # same split as motor_driver
    for _ in range(400):
        fx, mz, _, _ = dob.update(-tl / P.Kt, 0.0, -tr / P.Kt, 0.0, DT)
    assert fx == pytest.approx(F, abs=1e-6)
    assert mz == pytest.approx(Mz, abs=1e-6)


def test_deadband():
    assert deadband(0.5, 1.0) == 0.0
    assert deadband(3.0, 1.0) == 2.0
    assert deadband(-3.0, 1.0) == -2.0


def test_admittance_steady_state_and_limits():
    a = Admittance(AdmittanceParams(M=25, B=50, f_deadband=1.0))
    for _ in range(500):                       # no pull: reach v_nav
        v, w, _ = a.update(0.2, 0.5, 0.0, 0.02)
    assert v == pytest.approx(0.2, abs=1e-3) and w == pytest.approx(0.5, abs=1e-3)
    for _ in range(500):                       # 6 N pull (5 N after deadband): v = 0.2 - 5/50
        v, w, _ = a.update(0.2, 0.5, -6.0, 0.02)
    assert v == pytest.approx(0.1, abs=1e-3)
    assert w == pytest.approx(0.25, abs=1e-3)  # turn rate scaled to keep the path curvature
    for _ in range(500):                       # hard pull: stops, never reverses
        v, _, _ = a.update(0.2, 0.0, -30.0, 0.02)
    assert v == 0.0
    for _ in range(500):                       # push forward: never faster than Nav2
        v, _, _ = a.update(0.2, 0.0, 30.0, 0.02)
    assert v == pytest.approx(0.2)


def test_admittance_time_constant():
    a = Admittance(AdmittanceParams(M=25, B=50, f_deadband=0.0))
    for k in range(25):                        # 0.5 s = one time constant
        v, _, _ = a.update(0.2, 0.0, 0.0, 0.02)
    assert v == pytest.approx(0.2 * (1 - math.exp(-1)), rel=0.03)


def test_stop_is_rate_limited():
    a = Admittance(AdmittanceParams(M=25, B=50, f_deadband=1.0, a_stop=0.75))
    for _ in range(500):
        v, _, _ = a.update(0.15, 0.0, 0.0, 0.02)
    v1, _, _ = a.update(0.0, 0.0, 0.0, 0.02)          # Nav2 stops instantly
    assert v1 == pytest.approx(0.15 - 0.75 * 0.02)
    for _ in range(20):
        v, _, _ = a.update(0.0, 0.0, 0.0, 0.02)
    assert v == 0.0                                    # stopped within 0.2 s


def test_collision_stop_blocks_forward_push_when_stopped():
    a = Admittance(AdmittanceParams(M=25, B=50, f_deadband=1.0, a_stop=0.75))
    for _ in range(25):
        v, w, f_used = a.update(0.2, 0.4, 30.0, 0.02, stop_active=True)
        assert v == 0.0
        assert w == 0.0
        assert f_used == 0.0


def test_collision_stop_halts_moving_robot_despite_forward_push():
    a = Admittance(AdmittanceParams(M=25, B=50, f_deadband=1.0, a_stop=0.75))
    for _ in range(500):
        v, _, _ = a.update(0.2, 0.3, 0.0, 0.02)
    assert v == pytest.approx(0.2, abs=1e-3)

    # Stop triggers while user pushes forward: must still halt within v / a_stop + 1 tick
    for _ in range(15):
        v, w, f_used = a.update(0.2, 0.3, 30.0, 0.02, stop_active=True)
        assert w == 0.0
        assert f_used == 0.0
    assert v == 0.0

    # Once stop clears, normal admittance resumes
    for _ in range(500):
        v, w, _ = a.update(0.2, 0.3, 0.0, 0.02, stop_active=False)
    assert v == pytest.approx(0.2, abs=1e-3)
    assert w == pytest.approx(0.3, abs=1e-3)


def test_collision_stop_allows_backward_pull_without_reversing():
    a = Admittance(AdmittanceParams(M=25, B=50, f_deadband=1.0, a_stop=0.75))
    for _ in range(500):
        a.update(0.2, 0.0, 0.0, 0.02)
    v, w, f_used = a.update(0.2, 0.3, -15.0, 0.02, stop_active=True)
    assert w == 0.0
    assert f_used == pytest.approx(-14.0)
    assert 0.0 <= v < 0.2
