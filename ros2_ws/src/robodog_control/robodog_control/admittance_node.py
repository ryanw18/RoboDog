"""admittance_node: Nav2 speed + estimated handle force -> /cmd_vel for motor_driver.

    Nav2 ... collision_monitor -> /cmd_vel_nav_safe --+
                                                      +--> admittance --> /cmd_vel --> motor_driver
    dob_node -----------------> /handle_force_est ----+

With v_nav_const >= 0 the Nav2 input is ignored and the robot is asked to
drive straight at that speed (test mode, no Nav2 needed).

Publishes /admittance_state (Float64MultiArray): [v_nav, v_cmd, w_nav, w_cmd, f_hat, f_used, t].
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, WrenchStamped
from nav2_msgs.msg import CollisionMonitorState
from std_msgs.msg import Float64MultiArray

from robodog_control.admittance import Admittance, AdmittanceParams


class AdmittanceNode(Node):
    def __init__(self):
        super().__init__('admittance')
        d = AdmittanceParams()
        p = self.declare_parameters('', [
            ('M', d.M), ('B', d.B), ('f_deadband', d.f_deadband), ('a_stop', d.a_stop),
            ('rate_hz', 50.0),
            ('v_nav_const', -1.0),        # >= 0: drive straight at this speed, ignore Nav2
            ('straight_time', 12.0),      # [s] straight mode only: then v_nav -> 0 (walls!)
            ('nav_topic', '/cmd_vel_nav_safe'),
            ('collision_state_topic', '/collision_monitor_state'),
            ('input_timeout_s', 0.5),
        ])
        g = {x.name: x.value for x in p}
        self.ctrl = Admittance(AdmittanceParams(M=g['M'], B=g['B'], f_deadband=g['f_deadband'],
                                                a_stop=g['a_stop']))
        self.v_const = g['v_nav_const']
        self.straight_time = g['straight_time']
        self.t_start = None
        self.timeout = g['input_timeout_s']
        self.nav = (0.0, 0.0)
        self.t_nav = None
        self.f_hat = 0.0
        self.t_f = None
        self.collision_stop = False
        self.t_last = None

        self.create_subscription(Twist, g['nav_topic'], self.on_nav, 10)
        self.create_subscription(WrenchStamped, '/handle_force_est', self.on_force, 10)
        self.create_subscription(
            CollisionMonitorState, g['collision_state_topic'], self.on_collision_state, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(Float64MultiArray, '/admittance_state', 10)
        self.create_timer(1.0 / g['rate_hz'], self.tick)
        mode = (f'straight line at v_nav={self.v_const} m/s for {self.straight_time} s'
                if self.v_const >= 0
                else f'Nav2 input on {g["nav_topic"]}')
        self.get_logger().info(
            f'admittance: M={g["M"]} kg, B={g["B"]} N s/m (tau={g["M"] / g["B"]:.2f} s), '
            f'deadband={g["f_deadband"]} N, {mode}')

    def on_nav(self, msg: Twist):
        self.nav = (msg.linear.x, msg.angular.z)
        self.t_nav = self.get_clock().now()

    def on_force(self, msg: WrenchStamped):
        self.f_hat = msg.wrench.force.x
        self.t_f = self.get_clock().now()

    def on_collision_state(self, msg: CollisionMonitorState):
        self.collision_stop = (msg.action_type == CollisionMonitorState.STOP)

    def fresh(self, t, now):
        return t is not None and (now - t).nanoseconds * 1e-9 <= self.timeout

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        if self.t_last is None:
            self.t_last = self.t_start = now
            return
        dt = (now - self.t_last).nanoseconds * 1e-9
        self.t_last = now
        if dt <= 0.0:
            return

        if self.v_const >= 0.0:
            running = (now - self.t_start).nanoseconds * 1e-9 < self.straight_time
            v_nav, w_nav = (self.v_const if running else 0.0), 0.0
        elif self.fresh(self.t_nav, now):
            v_nav, w_nav = self.nav
        else:
            v_nav, w_nav = 0.0, 0.0          # Nav2 silent -> stop, like a stale cmd_vel
        f_hat = self.f_hat if self.fresh(self.t_f, now) else 0.0

        v, w, f_used = self.ctrl.update(
            v_nav, w_nav, f_hat, dt, stop_active=self.collision_stop)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(Float64MultiArray(
            data=[v_nav, v, w_nav, w, f_hat, f_used, now.nanoseconds * 1e-9]))


def main():
    rclpy.init()
    node = AdmittanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())     # leave the robot stopped
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
