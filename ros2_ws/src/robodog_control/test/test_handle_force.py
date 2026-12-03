"""Offline checks of the handle-pull profiles and wrench math (no ROS/Gazebo).

Run:  python3 -m pytest ros2_ws/src/robodog_control/test -q
"""

import math
import os
import statistics
import xml.etree.ElementTree as ET

import pytest

from robodog_control.handle_force import (
    OUProcess, PullParams, PullProfile, body_force, body_wrench_at_origin,
    world_wrench_at_origin)
import random

GRIP = (-0.5582, 0.0, 0.75)
MODEL_SDF = os.path.join(os.path.dirname(__file__), '..', '..', 'house_simulation',
                         'models', 'robodog', 'model.sdf')


def run(profile, t_end, dt=0.02):
    return [(k * dt, *profile.sample(k * dt)) for k in range(int(t_end / dt) + 1)]


# ---------- directions and the equivalent wrench ----------

def test_body_force_directions():
    assert body_force(5, 0) == pytest.approx((-5, 0, 0))            # straight back
    fx, fy, _ = body_force(5, 30)                                    # back-left
    assert fx < 0 and fy > 0 and math.hypot(fx, fy) == pytest.approx(5)


def test_sideways_pull_turns_the_robot():
    # Pull the grip (behind the axle) to the robot's left -> the tail swings left,
    # so the nose turns right: negative (clockwise) yaw torque.
    _, tau = body_wrench_at_origin(body_force(10, 90), GRIP)
    assert tau[2] == pytest.approx(GRIP[0] * 10)


def test_backward_pull_pitches_robot_backward():
    # Pulling back at 0.75 m height pitches nose-up (negative torque about +y).
    _, tau = body_wrench_at_origin(body_force(10, 0), GRIP)
    assert tau[1] == pytest.approx(-0.75 * 10)


def test_world_rotation():
    # Robot facing +y (yaw 90 deg): "straight back" is world -y.
    f_w, tau_w = world_wrench_at_origin(body_force(5, 0), GRIP, math.pi / 2)
    assert f_w == pytest.approx((0, -5, 0), abs=1e-12)
    f_b, tau_b = body_wrench_at_origin(body_force(5, 0), GRIP)
    # Rotation preserves torque magnitude and leaves z alone
    assert math.hypot(*tau_w) == pytest.approx(math.hypot(*tau_b))
    assert tau_w[2] == pytest.approx(tau_b[2])


# ---------- deterministic profiles ----------

def test_step_starts_holds_and_releases():
    log = run(PullProfile(PullParams('step', magnitude=5, t_start=2, duration=10)), 14)
    mag = lambda t: min(log, key=lambda r: abs(r[0] - t))[1]
    assert mag(1.9) == 0 and mag(2.1) == 5 and mag(11.9) == 5 and mag(12.1) == 0


def test_ramp_rises_linearly_then_holds():
    log = run(PullProfile(PullParams('ramp', magnitude=10, t_start=0, ramp_time=5,
                                     duration=0)), 8)
    mag = lambda t: min(log, key=lambda r: abs(r[0] - t))[1]
    assert mag(2.5) == pytest.approx(5, abs=0.05) and mag(7) == 10


def test_sine_never_negative_and_hits_peak():
    log = run(PullProfile(PullParams('sine', magnitude=8, freq_hz=1, t_start=0,
                                     duration=0)), 5, dt=0.005)
    mags = [r[1] for r in log]
    assert min(mags) >= 0 and max(mags) == pytest.approx(8, abs=0.01)


def test_cap():
    p = PullProfile(PullParams('step', magnitude=100, t_start=0, max_force=15))
    assert p.sample(1.0)[0] == 15


# ---------- Ornstein-Uhlenbeck ----------

def test_ou_same_seed_same_pull():
    a = run(PullProfile(PullParams('ou', t_start=0, duration=0, seed=7)), 20)
    b = run(PullProfile(PullParams('ou', t_start=0, duration=0, seed=7)), 20)
    c = run(PullProfile(PullParams('ou', t_start=0, duration=0, seed=8)), 20)
    assert a == b and a != c


@pytest.mark.parametrize('dt', [0.02, 0.1])
def test_ou_spread_matches_theory_at_any_rate(dt):
    # Exact discretization: the stationary std is sigma/sqrt(2 theta) whatever
    # the update rate. (Euler-Maruyama would drift off at large theta*dt.)
    ou = OUProcess(mu=0.0, theta=0.5, sigma=2.0, rng=random.Random(1))
    xs = [ou.step(dt) for _ in range(int(4000 / dt))]
    assert statistics.pstdev(xs) == pytest.approx(ou.stationary_std, rel=0.08)
    assert statistics.fmean(xs) == pytest.approx(0.0, abs=0.2)


def test_ou_pull_stays_in_bounds():
    p = PullParams('ou', magnitude=6, ou_sigma=6, t_start=0, duration=0, max_force=15,
                   ou_angle_max_deg=45, seed=3)
    for _, mag, ang in run(PullProfile(p), 300):
        assert 0 <= mag <= 15 and -45 <= ang <= 45


# ---------- guards that keep the node in sync with model.sdf ----------

def _model():
    return ET.parse(MODEL_SDF).getroot().find('model')


def test_grip_default_matches_handle_visual():
    base = next(l for l in _model().findall('link') if l.get('name') == 'base_link')
    grip = next(v for v in base.findall('visual') if v.get('name') == 'handle_grip_visual')
    xyz = tuple(float(x) for x in grip.findtext('pose').split()[:3])
    assert xyz == pytest.approx(GRIP)


def test_default_cap_cannot_tip_the_robot():
    """Static tipping force for a horizontal pull at the grip, about the rear
    casters (pull back) and the wheel axle (pull forward). The force cap must
    stay below the backward limit with margin for braking loads."""
    tot = mx = 0.0
    for link in _model().findall('link'):
        i = link.find('inertial')
        assert i is not None, f'{link.get("name")} has no inertial (SDF default is 1 kg!)'
        m = float(i.findtext('mass'))
        pose = i.findtext('pose') or link.findtext('pose') or '0 0 0 0 0 0'
        tot += m
        mx += m * float(pose.split()[0])
    x_com, W, h = mx / tot, tot * 9.81, GRIP[2] + 0.010   # contact plane at z = -0.010
    f_tip_back = W * (x_com - (-0.177)) / h
    assert tot == pytest.approx(35 * 0.45359237, rel=1e-3)
    assert PullParams().max_force < 0.75 * f_tip_back


def test_ou_realistic_settings_stay_in_bounds():
    p = PullParams(profile='ou', magnitude=5.0, ou_sigma=1.0, ou_angle_sigma_deg=8.0,
                   ou_angle_max_deg=20.0, max_force=8.0, ou_onset_s=2.0, t_start=0.0,
                   duration=0.0, seed=1)
    prof = PullProfile(p)
    mags, angs = [], []
    for k in range(int(300 / 0.02)):
        m, a = prof.sample(k * 0.02)
        mags.append(m); angs.append(a)
    assert mags[50] < 5.0 * 0.6                     # 1 s in: still fading in
    assert max(mags) <= 8.0 and max(abs(a) for a in angs) <= 20.0
    late = mags[200:]
    mean = sum(late) / len(late)
    std = (sum((x - mean) ** 2 for x in late) / len(late)) ** 0.5
    assert abs(mean - 5.0) < 0.4 and 0.6 < std < 1.4  # spread ~ sigma/sqrt(2 theta) = 1 N
