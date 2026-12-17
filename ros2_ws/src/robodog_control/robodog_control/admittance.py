"""Admittance controller: estimated handle force -> forward speed command. Pure Python.

    M dv/dt + B v = B v_nav + F        (F = estimated handle force, + = forward)

Steady state v = v_nav + F/B, so B sets how hard the user pulls to slow the robot
(full stop at F = -B v_nav) and M/B is the response time constant.

Guide-dog rules on top of the plain mass-damper:
  * deadband: |F| below f_deadband is ignored (observer baseline / model error),
    and the deadband is subtracted so the response stays continuous;
  * the robot never reverses and never goes faster than Nav2 asked:
    0 <= v <= v_nav. (Negative v_nav, e.g. a Nav2 back-up behavior, passes through.)
    When v_nav drops, the ceiling follows at most a_stop [m/s^2]: an instant
    0.15 -> 0 step made the speed loop overshoot into a backward roll.
  * the turn rate is scaled with the speed (w = w_nav * v / v_nav) so a slowed
    robot keeps following the same curved path instead of turning in place.
"""

from dataclasses import dataclass


@dataclass
class AdmittanceParams:
    M: float = 25.0           # [kg]    virtual mass      -> tau = M/B = 0.5 s
    B: float = 50.0           # [N s/m] virtual damping   -> stop at 10 N when v_nav = 0.2
    f_deadband: float = 1.0   # [N]
    v_min_turn: float = 0.02  # [m/s] below this v_nav, pass the turn rate through unscaled
    a_stop: float = 0.75      # [m/s^2] fastest the speed ceiling may fall when v_nav drops


def deadband(f: float, db: float) -> float:
    if abs(f) <= db:
        return 0.0
    return f - db if f > 0 else f + db


class Admittance:
    def __init__(self, p: AdmittanceParams):
        self.p = p
        self.v = 0.0
        self.v_ceiling = 0.0

    def update(self, v_nav: float, w_nav: float, f_hat: float, dt: float,
               stop_active: bool = False):
        """Returns (v_cmd, w_cmd, f_used)."""
        p = self.p
        if stop_active:
            v_nav = 0.0
            w_nav = 0.0
            f_hat = min(f_hat, 0.0)
        if v_nav < 0.0:                      # back-up behaviors: don't interfere
            self.v = self.v_ceiling = v_nav
            return v_nav, w_nav, 0.0
        f = deadband(f_hat, p.f_deadband)
        self.v += dt * (p.B * (v_nav - self.v) + f) / p.M
        v_max = max(v_nav, self.v_ceiling - p.a_stop * dt)   # ceiling falls at <= a_stop
        self.v = min(max(self.v, 0.0), v_max)
        self.v_ceiling = v_max
        w = w_nav * self.v / v_nav if v_nav > p.v_min_turn else w_nav
        return self.v, w, f

    def reset(self):
        self.v = self.v_ceiling = 0.0
