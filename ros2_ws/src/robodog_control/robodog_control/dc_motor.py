"""DC motor model + wheel speed controller for the RoboDog wheels.

Pure Python, no ROS imports, so it can be unit-tested and simulated offline.

Model (all quantities referred to the WHEEL side of the gearbox):

    V = R i + L di/dt + Ke * w          (armature circuit)
    tau_m = Kt * i                      (motor torque at the wheel)
    J dw/dt = tau_m - b w - tau_load    (handled by Gazebo, not here)

We drop L: for a small servo motor L/R is well under 1 ms, much faster than
the mechanics (~ms) and the 200 Hz control loop. The current is then
quasi-static:

    i = (V - Ke w) / R
    tau_m = (Kt/R) V - (Kt Ke / R) w
          = tau_source(V)  -  b_e w

The split matters for simulation. The -b_e w term is the back-EMF acting as
viscous damping, and it is stiff (mechanical time constant J R/(Kt Ke) is a
few ms). If this node applied it from a 5 ms-old wheel speed, the discrete
loop could go unstable. So b_e goes into the SDF joint <damping>, where the
physics engine applies it at every 1 ms step. This node only applies
tau_source = (Kt/R) V.

Parameters default to the TurtleBot3 Waffle's DYNAMIXEL XM430-W210 at 12 V:
    stall torque 3.0 N*m, stall current 2.3 A, no-load speed 77 rpm, 212.6:1.
These are datasheet values referred to the output shaft, so gearbox losses
are already folded in. That's why Kt (1.30) != Ke (1.49): for an ideal motor
in SI units they would be equal, and the ratio Kt/Ke ~ 0.88 roughly works as
an efficiency.
"""

from dataclasses import dataclass
import math


@dataclass
class MotorParams:
    v_supply: float = 12.0          # [V]
    stall_torque: float = 3.0       # [N*m] at the wheel, at v_supply
    stall_current: float = 2.3      # [A] at v_supply
    no_load_rpm: float = 77.0       # [rpm] at the wheel, at v_supply

    @property
    def R(self) -> float:           # armature resistance [ohm]
        return self.v_supply / self.stall_current

    @property
    def Kt(self) -> float:          # torque constant, wheel side [N*m/A]
        return self.stall_torque / self.stall_current

    @property
    def Ke(self) -> float:          # back-EMF constant, wheel side [V*s/rad]
        return self.v_supply / (self.no_load_rpm * 2.0 * math.pi / 60.0)

    @property
    def b_emf(self) -> float:       # back-EMF damping -> SDF <damping> [N*m*s/rad]
        return self.Kt * self.Ke / self.R

    @property
    def w_max(self) -> float:       # no-load wheel speed [rad/s]
        return self.v_supply / self.Ke

    def source_torque(self, v: float) -> float:
        """Torque to apply in Gazebo (the back-EMF part is in the SDF damping)."""
        return self.Kt / self.R * v

    def current(self, v: float, w: float) -> float:
        """Armature current for terminal voltage v and wheel speed w."""
        return (v - self.Ke * w) / self.R


@dataclass
class SpeedPI:
    """Wheel speed loop: back-EMF feedforward + PI, voltage saturation,
    conditional-integration anti-windup. Plays the role of the servo's
    built-in velocity mode."""

    kp: float           # [V / (rad/s)]
    ki: float           # [V / rad]
    ke_ff: float        # feedforward gain, normally MotorParams.Ke [V*s/rad]
    v_max: float        # [V]
    integ: float = 0.0  # integrator state [V]

    def update(self, w_ref: float, w_meas: float, dt: float) -> float:
        e = w_ref - w_meas
        v_unsat = self.ke_ff * w_ref + self.kp * e + self.integ + self.ki * e * dt
        v = max(-self.v_max, min(self.v_max, v_unsat))
        # Only integrate when not saturated, or when the error would pull us
        # back out of saturation.
        if v == v_unsat or (v_unsat > v and e < 0) or (v_unsat < v and e > 0):
            self.integ += self.ki * e * dt
        return v

    def reset(self) -> None:
        self.integ = 0.0


def diff_drive_ik(v: float, omega: float, wheel_sep: float, wheel_r: float):
    """Body twist (v [m/s], omega [rad/s]) -> wheel speeds (wL, wR) [rad/s]."""
    w_l = (v - omega * wheel_sep / 2.0) / wheel_r
    w_r = (v + omega * wheel_sep / 2.0) / wheel_r
    return w_l, w_r
