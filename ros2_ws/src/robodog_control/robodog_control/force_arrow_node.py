"""force_arrow_node: draw the handle pull as 3D arrows, in Gazebo and in RViz.

    red arrow  = the true pull (/handle_force_true), from the grip, in its real
                 direction, length proportional to magnitude
    blue arrow = the observer's estimate (/handle_force_est), along the heading,
                 drawn just above the red one so the two can be compared

Gazebo: Harmonic's marker manager has no arrow primitive, so each arrow is a
cylinder + cone (see arrow_geom.py) sent to the GUI's /marker_array service at
~10 Hz through the gz-transport Python bindings. The markers are parented to the
robot's own base_link visual ("robodog::base_link"), so they ride on Gazebo's true
pose: no localization, no drift. (A first version placed them in world coordinates
from TF, and AMCL/odometry error made them wander off the handle.) If the bindings
aren't installed, only the RViz arrows are published.

Each input goes stale after input_timeout_s without messages (e.g. handle_pull was
stopped), and its arrow disappears.

RViz: visualization_msgs/MarkerArray on /handle_force_markers, frame base_link.
"""

import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Point, WrenchStamped
from visualization_msgs.msg import Marker, MarkerArray
from robodog_control.arrow_geom import arrow_parts

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.marker_pb2 import Marker as GzMarker
    from gz.msgs10.marker_v_pb2 import Marker_V as GzMarkerV
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
    HAVE_GZ = True
except ImportError:                     # bindings not installed: RViz only
    HAVE_GZ = False

COLORS = {'true': (0.9, 0.1, 0.1), 'est': (0.1, 0.35, 0.95)}


class ForceArrows(Node):
    def __init__(self):
        super().__init__('force_arrows')
        p = self.declare_parameters('', [
            ('grip_xyz', [-0.5582, 0.0, 0.75]),   # must match the handle in model.sdf
            ('scale_m_per_N', 0.06),              # 5 N -> 30 cm
            ('shaft_diameter', 0.025),
            ('head_length', 0.07),
            ('est_offset_z', 0.08),               # blue arrow drawn this far above the red one
            ('gz_rate_hz', 10.0),
            ('gz_parent', 'robodog::base_link'),  # Gazebo visual the arrows ride on
            ('input_timeout_s', 0.3),
            ('min_force', 0.2),                   # [N] hide arrows below this
            ('show_estimate', True),
        ])
        g = {x.name: x.value for x in p}
        self.grip = tuple(g['grip_xyz'])
        self.k = g['scale_m_per_N']
        self.d = g['shaft_diameter']
        self.head = g['head_length']
        self.dz = g['est_offset_z']
        self.gz_parent = g['gz_parent']
        self.timeout = g['input_timeout_s']
        self.f_min = g['min_force']
        self.show_est = g['show_estimate']
        self.f_true = (0.0, 0.0, 0.0)
        self.f_est = 0.0
        self.t_true = self.t_est = None
        self.gz_shown = set()          # marker ids currently drawn in Gazebo

        self.create_subscription(WrenchStamped, '/handle_force_true', self.on_true, 10)
        self.create_subscription(WrenchStamped, '/handle_force_est', self.on_est, 10)
        self.rviz_pub = self.create_publisher(MarkerArray, '/handle_force_markers', 10)
        self.create_timer(0.05, self.publish_rviz)

        if HAVE_GZ:
            self.gz = GzNode()
            self.gz_period = 1.0 / g['gz_rate_hz']
            self.stop = threading.Event()
            threading.Thread(target=self.gz_loop, daemon=True).start()
            self.get_logger().info('drawing force arrows in Gazebo (/marker_array) and RViz')
        else:
            self.get_logger().warn('gz-transport Python bindings not found: RViz arrows only '
                                   '(add MarkerArray /handle_force_markers in RViz)')

    # ------------------------------------------------------------ inputs
    def on_true(self, msg):
        f = msg.wrench.force
        self.f_true = (f.x, f.y, f.z)
        self.t_true = self.get_clock().now()

    def on_est(self, msg):
        self.f_est = msg.wrench.force.x
        self.t_est = self.get_clock().now()

    def fresh(self, t):
        return t is not None and \
            (self.get_clock().now() - t).nanoseconds * 1e-9 <= self.timeout

    def arrows_body(self):
        """[(name, start, vector)] in the base_link frame; zero vector = hide."""
        ft = self.f_true if self.fresh(self.t_true) else (0.0, 0.0, 0.0)
        if math.sqrt(sum(c * c for c in ft)) < self.f_min:
            ft = (0.0, 0.0, 0.0)
        out = [('true', self.grip, tuple(self.k * c for c in ft))]
        if self.show_est:
            fe = self.f_est if self.fresh(self.t_est) else 0.0
            if abs(fe) < self.f_min:
                fe = 0.0
            start = (self.grip[0], self.grip[1], self.grip[2] + self.dz)
            out.append(('est', start, (self.k * fe, 0.0, 0.0)))
        return out

    # ------------------------------------------------------------ RViz
    def publish_rviz(self):
        arr = MarkerArray()
        for i, (name, start, vec) in enumerate(self.arrows_body()):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id = 'handle_force', i
            m.type = Marker.ARROW
            if math.sqrt(sum(c * c for c in vec)) < 1e-3:
                m.action = Marker.DELETE
            else:
                m.action = Marker.ADD
                m.points = [Point(x=start[0], y=start[1], z=start[2]),
                            Point(x=start[0] + vec[0], y=start[1] + vec[1], z=start[2] + vec[2])]
                m.scale.x, m.scale.y, m.scale.z = self.d, 2.2 * self.d, self.head
                m.color.r, m.color.g, m.color.b = COLORS[name]
                m.color.a = 1.0
                m.pose.orientation.w = 1.0
            arr.markers.append(m)
        self.rviz_pub.publish(arr)

    # ------------------------------------------------------------ Gazebo
    def gz_markers(self):
        mv = GzMarkerV()
        for i, (name, start, vec) in enumerate(self.arrows_body()):
            parts = arrow_parts(start, vec, self.head)   # in base_link = parent frame
            for j, part in enumerate(('shaft', 'head')):
                mid = 2 * i + j + 1
                if parts is None:
                    if mid in self.gz_shown:          # delete once, not every tick
                        m = mv.marker.add()
                        m.ns, m.id, m.action = 'handle_force', mid, GzMarker.DELETE_MARKER
                        self.gz_shown.discard(mid)
                    continue
                self.gz_shown.add(mid)
                m = mv.marker.add()
                m.ns, m.id = 'handle_force', mid
                center, height = parts[part]
                m.action = GzMarker.ADD_MODIFY
                m.parent = self.gz_parent
                m.type = GzMarker.CYLINDER if part == 'shaft' else GzMarker.CONE
                m.pose.position.x, m.pose.position.y, m.pose.position.z = center
                (m.pose.orientation.x, m.pose.orientation.y,
                 m.pose.orientation.z, m.pose.orientation.w) = parts['q']
                w = self.d if part == 'shaft' else 2.2 * self.d
                m.scale.x, m.scale.y, m.scale.z = w, w, height
                r, gg, b = COLORS[name]
                for c in (m.material.ambient, m.material.diffuse, m.material.emissive):
                    c.r, c.g, c.b, c.a = r, gg, b, 1.0
        return mv

    def gz_loop(self):
        warned = False
        while not self.stop.wait(self.gz_period):
            mv = self.gz_markers()
            if not len(mv.marker):
                continue
            try:
                self.gz.request('/marker_array', mv, GzMarkerV, GzBoolean, 200)
            except Exception as e:      # GUI closed / not up yet: keep trying quietly
                if not warned:
                    self.get_logger().warn(f'Gazebo marker request failed: {e}')
                    warned = True

    def clear_gz(self):
        if not HAVE_GZ:
            return
        self.stop.set()
        mv = GzMarkerV()
        m = mv.marker.add()
        m.ns, m.action = 'handle_force', GzMarker.DELETE_ALL
        try:
            self.gz.request('/marker_array', mv, GzMarkerV, GzBoolean, 500)
        except Exception:
            pass


def main():
    rclpy.init()
    node = ForceArrows()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.clear_gz()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
