"""dob_node: /motor_state -> disturbance observer -> /handle_force_est.

Uses only what a real motor driver reports (current and wheel speed per
wheel), never the injected load. See dob.py for the math.

/handle_force_est (WrenchStamped, base_link): force.x = estimated pull along
the heading (+ = forward, so a backward pull is negative), torque.z = yaw
moment about the axle center. Same convention as /handle_force_true, so the
two can be plotted on top of each other.
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray

from robodog_control.dob import DobParams, HandleForceDOB

# /motor_state layout: per wheel [V, i, w, tau, w_ref], left then right, then sim time [s]
I_L, W_L, I_R, W_R, STAMP = 1, 2, 6, 7, 10


class DobNode(Node):
    def __init__(self):
        super().__init__('dob')
        d = DobParams()
        p = self.declare_parameters('', [
            ('J', d.J), ('b', d.b), ('g', d.g),
            ('stall_torque', 3.0), ('stall_current', 2.3),
            ('wheel_radius', d.r), ('wheel_separation', d.sep),
        ])
        g = {x.name: x.value for x in p}
        self.params = DobParams(J=g['J'], b=g['b'], g=g['g'],
                                Kt=g['stall_torque'] / g['stall_current'],
                                r=g['wheel_radius'], sep=g['wheel_separation'])
        self.dob = HandleForceDOB(self.params)
        self.t_last = None
        self.pub = self.create_publisher(WrenchStamped, '/handle_force_est', 10)
        self.create_subscription(Float64MultiArray, '/motor_state', self.on_state, 50)
        pp = self.params
        self.get_logger().info(
            f'DOB: J={pp.J:.3e} kg m^2, b={pp.b:.3e} N m s/rad, g={pp.g:.1f} rad/s '
            f'(tau={1e3 / pp.g:.0f} ms), Kt={pp.Kt:.3f} N m/A')

    def on_state(self, msg: Float64MultiArray):
        d = msg.data
        t = d[STAMP] if len(d) > STAMP else self.get_clock().now().nanoseconds * 1e-9
        if self.t_last is None:
            self.t_last = t
            return
        dt = t - self.t_last
        self.t_last = t
        if dt <= 0.0 or dt > 0.1:          # paused / reset sim: restart the filter
            self.dob = HandleForceDOB(self.params)
            return
        fx, mz, _, _ = self.dob.update(d[I_L], d[W_L], d[I_R], d[W_R], dt)

        out = WrenchStamped()
        out.header.stamp = Time(seconds=t).to_msg()
        out.header.frame_id = 'base_link'
        out.wrench.force.x = fx
        out.wrench.torque.z = mz
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DobNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
