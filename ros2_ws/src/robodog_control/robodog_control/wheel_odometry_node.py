"""wheel_odometry_node: wheel encoder odometry on /odom.

Replaces the odometry that the DiffDrive plugin used to publish, so the EKF and
Cartographer pipeline keeps working unchanged. Like DiffDrive, it integrates
wheel joint positions (encoders), so it drifts with wheel slip instead of
being ground truth.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

JOINTS = ('wheel_left_joint', 'wheel_right_joint')


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        self.sep = self.declare_parameter('wheel_separation', 0.287).value
        self.r = self.declare_parameter('wheel_radius', 0.033).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.x = self.y = self.th = 0.0
        self.prev = None          # (t, qL, qR)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)

    def on_js(self, msg: JointState):
        if not all(j in msg.name for j in JOINTS) or len(msg.position) < len(msg.name):
            return
        q = [msg.position[msg.name.index(j)] for j in JOINTS]
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.prev is None:
            self.prev = (t, *q)
            return
        dt = t - self.prev[0]
        if dt <= 0.0:
            return
        d_l = (q[0] - self.prev[1]) * self.r
        d_r = (q[1] - self.prev[2]) * self.r
        self.prev = (t, *q)

        ds, dth = (d_r + d_l) / 2.0, (d_r - d_l) / self.sep
        # Midpoint integration
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))

        o = Odometry()
        o.header.stamp = msg.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z = math.sin(self.th / 2.0)
        o.pose.pose.orientation.w = math.cos(self.th / 2.0)
        o.twist.twist.linear.x = ds / dt
        o.twist.twist.angular.z = dth / dt
        # Diagonal covariances so robot_localization has something sane to weight
        for i, c in zip((0, 7, 35), (1e-3, 1e-3, 1e-2)):
            o.pose.covariance[i] = c
        for i, c in zip((0, 7, 35), (1e-3, 1e-3, 1e-2)):
            o.twist.covariance[i] = c
        self.pub.publish(o)


def main():
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
