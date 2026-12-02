"""handle_pull_node: scripted handle force -> Gazebo, plus the ground truth.

    profile (step/ramp/sine/ou)  ->  force at the grip (body frame)
        -> equivalent wrench at the base origin, rotated to world by the /odom yaw
        -> /world/house/wrench/persistent  (ros_gz_bridge -> ApplyLinkWrench)
    and publishes what it applied on /handle_force_true (body frame), which is
    the reference to plot the disturbance observer's estimate against.

Why two link names
------------------
ApplyLinkWrench has no "replace" for persistent wrenches: each message is
ADDED to a list and every entry is applied every step until a clear message
removes all wrenches for that entity. Clears are processed at the start of the
next physics step, but new wrenches are added the moment they arrive. So
"clear X, then add X" on one link can wipe out the new wrench too, leaving zero
force until the next update.

Instead we alternate between base_link and base_footprint. They are welded
together and share the same origin, so a wrench on either is identical. Each
update clears the link holding the OLD wrench and puts the NEW wrench on the
other one, so a clear can never delete the wrench just sent. The worst case is
one 1 ms physics step with both or neither applied. We also only resend when
the wrench actually changes, so constant profiles have no glitches at all.

Run (sim already up):
    ros2 launch robodog_control handle_pull.launch.py profile:=step magnitude:=5.0
"""

import math
import signal

import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Vector3, WrenchStamped
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity, EntityWrench

from robodog_control.handle_force import (
    PROFILES, PullParams, PullProfile, body_force, body_wrench_at_origin,
    world_wrench_at_origin)

LINKS = ('base_link', 'base_footprint')


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class HandlePull(Node):
    def __init__(self):
        super().__init__('handle_pull')
        d = PullParams()
        p = self.declare_parameters('', [
            ('profile', d.profile), ('magnitude', d.magnitude), ('angle_deg', d.angle_deg),
            ('t_start', d.t_start), ('duration', d.duration), ('ramp_time', d.ramp_time),
            ('freq_hz', d.freq_hz), ('max_force', d.max_force),
            ('ou_theta', d.ou_theta), ('ou_sigma', d.ou_sigma),
            ('ou_angle_sigma_deg', d.ou_angle_sigma_deg),
            ('ou_angle_max_deg', d.ou_angle_max_deg), ('ou_onset_s', d.ou_onset_s),
            ('seed', d.seed),
            ('rate_hz', 50.0),
            ('grip_xyz', [-0.5582, 0.0, 0.75]),   # must match the handle in model.sdf
            ('world_name', 'house'),
            ('model_name', 'robodog'),
            ('spawn_yaw', 0.0),                  # world yaw of the odom frame
            ('resend_tol', 0.005),               # [N, N*m] skip resends smaller than this
            ('inject', 'wheels'),                # 'wheels': motor_driver applies it as wheel
                                                 # load; 'wrench': Gazebo ApplyLinkWrench
        ])
        g = {x.name: x.value for x in p}
        if g['profile'] not in PROFILES:
            raise ValueError(f'profile must be one of {PROFILES}')
        self.params = PullParams(**{k: g[k] for k in PullParams.__dataclass_fields__})
        self.profile = PullProfile(self.params)
        self.grip = tuple(g['grip_xyz'])
        self.spawn_yaw = g['spawn_yaw']
        self.tol = g['resend_tol']
        if g['inject'] not in ('wheels', 'wrench'):
            raise ValueError("inject must be 'wheels' or 'wrench'")
        self.use_wrench = g['inject'] == 'wrench'
        self.links = [f'{g["model_name"]}::{name}' for name in LINKS]

        world = g['world_name']
        self.wrench_pub = self.create_publisher(
            EntityWrench, f'/world/{world}/wrench/persistent', 10)
        self.clear_pub = self.create_publisher(Entity, f'/world/{world}/wrench/clear', 10)
        self.truth_pub = self.create_publisher(WrenchStamped, '/handle_force_true', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

        self.yaw_odom = None
        self.t0 = None
        self.active_idx = None     # which of self.links currently holds the wrench
        self.last_sent = None
        self.create_timer(1.0 / g['rate_hz'], self.tick)
        self.get_logger().info(
            f'profile={self.params.profile} magnitude={self.params.magnitude} N '
            f'angle={self.params.angle_deg} deg t_start={self.params.t_start} s '
            f'duration={self.params.duration} s grip={self.grip} '
            f'inject={"wrench" if self.use_wrench else "wheels"}')

    def on_odom(self, msg: Odometry):
        self.yaw_odom = yaw_from_quat(msg.pose.pose.orientation)

    def entity(self, idx: int) -> Entity:
        return Entity(name=self.links[idx], type=Entity.LINK)

    def send(self, force, torque):
        new = 1 if self.active_idx == 0 else 0
        if self.active_idx is not None:
            self.clear_pub.publish(self.entity(self.active_idx))   # clear the OLD link...
        if any(abs(c) > 0.0 for c in force + torque):
            msg = EntityWrench(entity=self.entity(new))           # ...then load the other one
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.wrench.force = Vector3(x=force[0], y=force[1], z=force[2])
            msg.wrench.torque = Vector3(x=torque[0], y=torque[1], z=torque[2])
            self.wrench_pub.publish(msg)
            self.active_idx = new
        else:
            self.active_idx = None
        self.last_sent = force + torque

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:          # /clock not received yet
            return
        if self.yaw_odom is None:
            self.get_logger().warn('waiting for /odom (needed to rotate the pull into world)',
                                   throttle_duration_sec=5.0)
            return
        if self.t0 is None:
            self.t0 = now
        t = (now - self.t0).nanoseconds * 1e-9

        mag, ang = self.profile.sample(t)
        f_body = body_force(mag, ang)
        yaw = self.spawn_yaw + self.yaw_odom
        f_w, tau_w = world_wrench_at_origin(f_body, self.grip, yaw)

        cur = f_w + tau_w
        if self.use_wrench and (self.last_sent is None or
                               max(abs(a - b) for a, b in zip(cur, self.last_sent)) > self.tol):
            self.send(f_w, tau_w)

        f_b, tau_b = body_wrench_at_origin(f_body, self.grip)
        truth = WrenchStamped()
        truth.header.stamp = now.to_msg()
        truth.header.frame_id = 'base_link'   # force at the grip; torque about base origin
        truth.wrench.force = Vector3(x=f_b[0], y=f_b[1], z=f_b[2])
        truth.wrench.torque = Vector3(x=tau_b[0], y=tau_b[1], z=tau_b[2])
        self.truth_pub.publish(truth)

    def clear_all(self):
        for i in range(len(self.links)):
            self.clear_pub.publish(self.entity(i))


def main():
    # Handle Ctrl-C ourselves: rclpy's default handler shuts the context down
    # first, and then we could no longer publish the clear, leaving a
    # persistent wrench pulling the robot until Gazebo restarts.
    # Ctrl-C only sets a flag: a KeyboardInterrupt raised while rclpy is inside
    # its C++ take_message() surfaces as a pybind11 RuntimeError traceback.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HandlePull()
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.clear_all()
        time.sleep(0.3)               # give the bridge time to forward the clears
        node.get_logger().info('cleared handle wrench')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
