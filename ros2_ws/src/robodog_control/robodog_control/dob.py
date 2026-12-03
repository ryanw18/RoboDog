"""Disturbance observer (DOB) for the handle force. Pure Python, no ROS.

Per-wheel model (wheel side of the gearbox, back-EMF already inside i):

    J dw/dt = Kt*i - b*w + tau_h            tau_h = handle load on this wheel

Solving for tau_h needs dw/dt, which amplifies noise. The DOB low-passes the
whole balance with Q(s) = g/(s+g) instead:

    tau_hat = Q(s) [ J*s*w - Kt*i + b*w ]

With an exact model this is exactly Q(s)*tau_h: the true load through a
first-order lag of time constant 1/g. The derivative never appears raw, only
as Q(s)*s = g*s/(s+g). Written with one filter state, using
J*g*s/(s+g) = J*g - J*g^2/(s+g):

    tau_hat = J*g*w + x,     x = Q(s)[ -J*g*w - Kt*i + b*w ]

Two wheels -> body force and yaw moment (inverse of the wheel-load injection
in motor_driver_node):

    F_x = (tau_L + tau_R) / r          + = forward
    M_z = (tau_R - tau_L) * sep / (2 r)
"""

from dataclasses import dataclass
import math


@dataclass
class DobParams:
    J: float = 8.7e-3     # [kg m^2] equivalent inertia per wheel (identify from data!)
    b: float = 0.0        # [N m s/rad] extra viscous friction per wheel (back-EMF is in i)
    Kt: float = 3.0 / 2.3  # [N m/A] wheel-side torque constant
    g: float = 25.0       # [rad/s] observer bandwidth (Q-filter corner)
    r: float = 0.033      # [m] wheel radius
    sep: float = 0.287    # [m] wheel separation


class WheelDOB:
    """Disturbance torque estimate for one wheel."""

    def __init__(self, p: DobParams):
        self.p = p
        self.x = None      # filter state, set on the first sample
        self.u_prev = 0.0

    def update(self, i: float, w: float, dt: float) -> float:
        p = self.p
        u = -p.J * p.g * w - p.Kt * i + p.b * w       # input to the low-pass
        if self.x is None:                            # start from tau_hat = 0
            self.x, self.u_prev = -p.J * p.g * w, u
        a = math.exp(-p.g * dt)                       # discrete pole of g/(s+g)
        # Trapezoidal input (average of this and the last sample): with u_k alone the
        # filtered derivative lags a*dt/(1-a) instead of 1/g, which reads as a J that is
        # ~6 % too small at g=25, dt=5 ms. The average matches the 1/g lag to ~0.1 %.
        self.x = a * self.x + (1.0 - a) * 0.5 * (u + self.u_prev)
        self.u_prev = u
        return p.J * p.g * w + self.x                 # tau_hat [N m]

    def reset(self):
        self.x = None


class HandleForceDOB:
    """Both wheels -> estimated handle force along the heading and yaw moment."""

    def __init__(self, p: DobParams):
        self.p = p
        self.left, self.right = WheelDOB(p), WheelDOB(p)

    def update(self, i_l, w_l, i_r, w_r, dt):
        tl = self.left.update(i_l, w_l, dt)
        tr = self.right.update(i_r, w_r, dt)
        fx = (tl + tr) / self.p.r
        mz = (tr - tl) * self.p.sep / (2.0 * self.p.r)
        return fx, mz, tl, tr
