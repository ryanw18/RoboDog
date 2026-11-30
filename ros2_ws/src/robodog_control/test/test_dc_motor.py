"""Offline checks of the motor model and speed loop (no ROS/Gazebo needed).

Run:  python3 -m pytest ros2_ws/src/robodog_control/test -q
"""

import math

import pytest

from robodog_control.dc_motor import MotorParams, SpeedPI, diff_drive_ik

M = MotorParams()
WHEEL_R = 0.033
# Straight-line equivalent inertia seen by ONE wheel: half the robot mass
# reflected through the wheel radius, plus the wheel's own izz.
# (No reflected rotor inertia yet; see the README for why that's an open question.)
ROBOT_MASS = 35 * 0.45359237     # [kg] ballasted to 35 lb (model.sdf)
J_WHEEL = ROBOT_MASS / 2 * WHEEL_R**2 + 2.07e-5


def test_datasheet_consistency():
    # Stall: w = 0, V = 12 -> datasheet stall torque and current
    assert M.current(12.0, 0.0) == pytest.approx(2.3)
    assert M.Kt * M.current(12.0, 0.0) == pytest.approx(3.0)
    # No load: zero current at 77 rpm
    assert M.current(12.0, 77 * 2 * math.pi / 60) == pytest.approx(0.0, abs=1e-12)
    # Top speed should match the TurtleBot3 Waffle's ~0.26 m/s spec
    assert M.w_max * WHEEL_R == pytest.approx(0.26, abs=0.01)
    # Value that has to be in the SDF <damping>
    assert M.b_emf == pytest.approx(0.372, abs=1e-3)


def test_ik():
    wl, wr = diff_drive_ik(0.1, 0.0, 0.287, WHEEL_R)
    assert wl == pytest.approx(wr) == pytest.approx(0.1 / WHEEL_R)
    wl, wr = diff_drive_ik(0.0, 1.0, 0.287, WHEEL_R)
    assert wl == pytest.approx(-wr)


def simulate(kp, ki, w_ref, t_end=1.5, load=lambda t: 0.0,
             dt_phys=1e-3, dt_ctrl=5e-3, J=J_WHEEL):
    """One wheel, the way Gazebo + this node split the job:
    physics at 1 ms, back-EMF damping implicit in the physics step,
    controller at 5 ms with zero-order-hold torque."""
    pi = SpeedPI(kp, ki, M.Ke, M.v_supply)
    w, v, t, next_ctrl = 0.0, 0.0, 0.0, 0.0
    log = []
    while t < t_end:
        if t >= next_ctrl - 1e-12:
            v = pi.update(w_ref, w, dt_ctrl)
            tau_src = M.source_torque(v)
            next_ctrl += dt_ctrl
        # semi-implicit Euler: damping evaluated at the new velocity
        w = (J * w + dt_phys * (tau_src - load(t))) / (J + dt_phys * M.b_emf)
        t += dt_phys
        log.append((t, w, v, M.current(v, w)))
    return log


def test_step_tracks_and_load_shows_in_current():
    w_ref = 0.2 / WHEEL_R                        # 0.2 m/s
    tau_load = 10.0 * WHEEL_R / 2                # 10 N handle pull, split over 2 wheels
    log = simulate(0.5, 10.0, w_ref, t_end=2.0,
                   load=lambda t: tau_load if t > 1.0 else 0.0)
    at = lambda T: min(log, key=lambda r: abs(r[0] - T))
    _, w1, _, i1 = at(0.95)
    _, w2, _, i2 = at(1.95)
    assert w1 == pytest.approx(w_ref, rel=0.01)   # tracks before load
    assert w2 == pytest.approx(w_ref, rel=0.01)   # PI rejects load
    # The load torque shows up as extra current: delta_i = tau_load / Kt
    assert (i2 - i1) == pytest.approx(tau_load / M.Kt, rel=0.02)


def kp_stability_limit(dt=5e-3, J=J_WHEEL):
    """P-only speed loop around the ZOH-discretized plant
    w[k+1] = a w[k] + (1-a)/b_e * tau[k],  a = exp(-b_e dt / J).
    With tau = (Kt/R) kp (w_ref - w), the closed-loop pole is
    a - (1-a) (Kt/R) kp / b_e, which leaves the unit circle at
    kp = b_e (1+a) / ((1-a) Kt/R)."""
    a = math.exp(-M.b_emf * dt / J)
    return M.b_emf * (1 + a) / ((1 - a) * M.Kt / M.R)


@pytest.mark.parametrize("scale,stable", [(0.8, True), (1.3, False)])
def test_kp_stability_limit(scale, stable):
    kp = scale * kp_stability_limit()
    log = simulate(kp, 0.0, 3.0, t_end=0.5)
    # sample at controller instants, look at the last 20 control periods
    w = [r[1] for r in log[4::5]][-20:]
    swing = max(w) - min(w)
    assert (swing < 0.05) == stable


def test_default_gain_has_margin():
    assert 0.5 < 0.5 * kp_stability_limit()
