"""Handle-pull force profiles and the wrench math for applying them in Gazebo.

Pure Python, no ROS imports, so it can be unit-tested offline.

Conventions
-----------
Body frame = base_link (x forward, y left, z up). A pull is described by a
magnitude [N] and an angle [deg] measured from straight BACK, positive toward
the robot's left:

    angle =   0  -> pulling straight back       F_body = (-F, 0, 0)
    angle = +30  -> back and to the left        F_body = (-F cos30, +F sin30, 0)

Profiles return (magnitude, angle_deg) as a function of time t since the pull
started. Before t_start and after t_start + duration the force is zero, so
every run also contains a release.

Why the "equivalent wrench"
---------------------------
Gazebo's ApplyLinkWrench applies a force at the link ORIGIN (base_link origin
here, on the floor between the wheels). Applying the handle force there would
leave out the moment the real handle produces. A force F acting at point p is
the same, for a rigid body, as F at the origin plus a torque p x F. So we send
(F, p x F) and the robot behaves exactly as if the grip were pulled: it feels
the yaw moment from sideways pulls and the pitch moment that could tip it.
"""

from dataclasses import dataclass
import math
import random

PROFILES = ('off', 'step', 'ramp', 'sine', 'ou')


@dataclass
class PullParams:
    profile: str = 'step'
    magnitude: float = 5.0      # [N] step/ramp level, sine peak, OU mean
    angle_deg: float = 0.0      # [deg] from straight back, + = left (fixed profiles)
    t_start: float = 2.0        # [s] quiet time before the pull (observer baseline)
    duration: float = 10.0      # [s] pull length; <= 0 means never release
    ramp_time: float = 5.0      # [s] ramp from 0 to magnitude
    freq_hz: float = 0.5        # [Hz] sine profile
    max_force: float = 15.0     # [N] hard cap (robot tips at ~23 N back, ~13 N forward)
    # Ornstein-Uhlenbeck random pull
    ou_theta: float = 0.5       # [1/s] pull-back rate toward the mean (1/theta = memory time)
    ou_sigma: float = 2.0       # [N/sqrt(s)] magnitude noise intensity
    ou_angle_sigma_deg: float = 15.0   # [deg/sqrt(s)] direction noise intensity
    ou_angle_max_deg: float = 45.0     # [deg] direction cap either side of straight back
    ou_onset_s: float = 0.0     # [s] OU only: fade the pull in over this long (0 = step on)
    seed: int = 0               # same seed -> same random pull, so runs are repeatable


class OUProcess:
    """Ornstein-Uhlenbeck process  dx = theta (mu - x) dt + sigma dW.

    A random walk with a spring back to mu: it wanders, but its spread stays
    bounded at sigma / sqrt(2 theta) instead of growing forever like a plain
    random walk. Updated with the EXACT discretization, so its statistics don't
    depend on the step size (i.e. on the node's rate or sim-time jitter):

        x_k+1 = mu + (x_k - mu) e^(-theta dt) + sigma sqrt((1 - e^(-2 theta dt)) / (2 theta)) n_k
    """

    def __init__(self, mu: float, theta: float, sigma: float, rng: random.Random, x0=None):
        self.mu, self.theta, self.sigma, self.rng = mu, theta, sigma, rng
        self.x = mu if x0 is None else x0

    def step(self, dt: float) -> float:
        if dt <= 0.0:
            return self.x
        a = math.exp(-self.theta * dt)
        sd = self.sigma * math.sqrt((1.0 - a * a) / (2.0 * self.theta))
        self.x = self.mu + (self.x - self.mu) * a + sd * self.rng.gauss(0.0, 1.0)
        return self.x

    @property
    def stationary_std(self) -> float:
        return self.sigma / math.sqrt(2.0 * self.theta)


class PullProfile:
    """Force magnitude and direction vs. time for one experiment."""

    def __init__(self, p: PullParams):
        if p.profile not in PROFILES:
            raise ValueError(f'profile must be one of {PROFILES}, got {p.profile!r}')
        self.p = p
        rng = random.Random(p.seed)
        self.ou_mag = OUProcess(p.magnitude, p.ou_theta, p.ou_sigma, rng)
        self.ou_ang = OUProcess(0.0, p.ou_theta, p.ou_angle_sigma_deg, rng)
        self.t_last = None

    def active(self, t: float) -> bool:
        p = self.p
        if p.profile == 'off' or t < p.t_start:
            return False
        return p.duration <= 0.0 or t < p.t_start + p.duration

    def sample(self, t: float):
        """(magnitude [N], angle [deg]) at time t. Call with non-decreasing t."""
        p = self.p
        dt = 0.0 if self.t_last is None else t - self.t_last
        self.t_last = t
        if p.profile == 'ou':           # keep the process running even while inactive
            mag, ang = self.ou_mag.step(dt), self.ou_ang.step(dt)
        if not self.active(t):
            return 0.0, 0.0

        tau = t - p.t_start
        if p.profile == 'step':
            mag, ang = p.magnitude, p.angle_deg
        elif p.profile == 'ramp':
            mag, ang = p.magnitude * min(1.0, tau / p.ramp_time), p.angle_deg
        elif p.profile == 'sine':
            # 0 -> magnitude -> 0, never negative (a handle can't push via a pull)
            mag = p.magnitude * 0.5 * (1.0 - math.cos(2.0 * math.pi * p.freq_hz * tau))
            ang = p.angle_deg
        elif p.ou_onset_s > 0.0:        # 'ou': mag, ang set above; optional fade-in
            mag *= min(1.0, tau / p.ou_onset_s)
        mag = min(max(mag, 0.0), p.max_force)
        ang = min(max(ang, -p.ou_angle_max_deg), p.ou_angle_max_deg) \
            if p.profile == 'ou' else ang
        return mag, ang


def body_force(magnitude: float, angle_deg: float):
    """Pull (magnitude, angle from back) -> force vector in the body frame."""
    a = math.radians(angle_deg)
    return (-magnitude * math.cos(a), magnitude * math.sin(a), 0.0)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def rotz(yaw: float, v):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def body_wrench_at_origin(f_body, grip_body):
    """Force at the grip -> (force, torque) about the base origin, body frame."""
    return f_body, cross(grip_body, f_body)


def world_wrench_at_origin(f_body, grip_body, yaw: float):
    """Same wrench expressed in the world frame, which is what ApplyLinkWrench wants.

    Assumes the robot stays level (only yaw), true for a ground robot that isn't
    tipping. Rotating both vectors works because R (p x F) = (R p) x (R F).
    """
    f_b, t_b = body_wrench_at_origin(f_body, grip_body)
    return rotz(yaw, f_b), rotz(yaw, t_b)
