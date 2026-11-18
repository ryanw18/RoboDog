"""motor_driver_node: /cmd_vel -> wheel speed loop -> motor voltage -> Gazebo torque.

Signal flow (per wheel):

    /cmd_vel --IK--> w_ref --PI+ff--> V --(Kt/R)--> tau_source --> Gazebo joint
                                       |                      (SDF damping adds -b_e*w)
    /joint_states ----> w_meas --------+--> i = (V - Ke*w)/R --> /motor_state

/motor_state is what a real motor driver would report (voltage, current,
speed). It is the input for the handle-force disturbance observer.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension

from robodog_control.dc_motor import MotorParams, SpeedPI, diff_drive_ik

JOINTS = ('wheel_left_joint', 'wheel_right_joint')
# /motor_state layout, per wheel, left first:
FIELDS = ('voltage_V', 'current_A', 'speed_rad_s', 'torque_Nm', 'speed_ref_rad_s')


class MotorDriver(Node):
    def __init__(self):
        super().__init__('motor_driver')
        p = self.declare_parameters('', [
            ('rate_hz', 200.0),
            ('wheel_separation', 0.287),
            ('wheel_radius', 0.033),
            ('v_supply', 12.0),
            ('stall_torque', 3.0),
            ('stall_current', 2.3),
            ('no_load_rpm', 77.0),
            ('kp', 0.5),
            ('ki', 10.0),
            ('cmd_timeout_s', 0.5),
            ('model_name', 'robodog'),
        ])
        g = {x.name: x.value for x in p}
        self.sep, self.r = g['wheel_separation'], g['wheel_radius']
        self.timeout = g['cmd_timeout_s']
        self.motor = MotorParams(g['v_supply'], g['stall_torque'],
                                 g['stall_current'], g['no_load_rpm'])
        m = self.motor
        self.pi = [SpeedPI(g['kp'], g['ki'], m.Ke, m.v_supply) for _ in JOINTS]

        self.get_logger().info(
            f'Motor: R={m.R:.3f} ohm, Kt={m.Kt:.3f} N*m/A, Ke={m.Ke:.3f} V*s/rad, '
            f'w_max={m.w_max:.2f} rad/s ({m.w_max * self.r:.3f} m/s). '
            f'SDF wheel <damping> must equal b_e = {m.b_emf:.3f} N*m*s/rad.')

        self.w_meas = [0.0, 0.0]
        self.w_ref = [0.0, 0.0]
        self.have_js = False
        self.last_cmd_time = None
        self.last_tick = None

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.torque_pubs = [
            self.create_publisher(
                Float64, f'/model/{g["model_name"]}/joint/{j}/cmd_force', 10)
            for j in JOINTS]
        self.state_pub = self.create_publisher(Float64MultiArray, '/motor_state', 10)
        self.create_timer(1.0 / g['rate_hz'], self.tick)

    def on_cmd(self, msg: Twist):
        self.w_ref = list(diff_drive_ik(msg.linear.x, msg.angular.z, self.sep, self.r))
        self.last_cmd_time = self.get_clock().now()

    def on_js(self, msg: JointState):
        for k, j in enumerate(JOINTS):
            if j in msg.name and msg.velocity:
                self.w_meas[k] = msg.velocity[msg.name.index(j)]
        self.have_js = True

    def tick(self):
        now = self.get_clock().now()
        if self.last_tick is None or not self.have_js:
            self.last_tick = now
            return
        dt = (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        if dt <= 0.0:   # sim paused or clock reset
            return

        # Stale command -> stop (same safety behavior as DiffDrive / real drivers)
        if self.last_cmd_time is None or \
                (now - self.last_cmd_time).nanoseconds * 1e-9 > self.timeout:
            self.w_ref = [0.0, 0.0]

        state = []
        for k in range(len(JOINTS)):
            v = self.pi[k].update(self.w_ref[k], self.w_meas[k], dt)
            self.torque_pubs[k].publish(Float64(data=self.motor.source_torque(v)))
            i = self.motor.current(v, self.w_meas[k])
            state += [v, i, self.w_meas[k], self.motor.Kt * i, self.w_ref[k]]

        msg = Float64MultiArray(data=state)
        msg.layout.dim = [
            MultiArrayDimension(label='wheel(left,right)', size=2, stride=2 * len(FIELDS)),
            MultiArrayDimension(label=','.join(FIELDS), size=len(FIELDS), stride=len(FIELDS)),
        ]
        self.state_pub.publish(msg)


def main():
    rclpy.init()
    node = MotorDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
