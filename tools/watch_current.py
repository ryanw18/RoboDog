#!/usr/bin/env python3
"""Print wheel currents twice a second, averaged, plus the force they imply.
Implied force assumes the robot is standing still: F = Kt (I_L + I_R) / r."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

KT = 3.0 / 2.3      # [N*m/A] stall torque / stall current (XM430-W210 @ 12 V)
R = 0.033           # [m] wheel radius
PERIOD = 0.5        # [s] averaging window / print rate

class Watch(Node):
    def __init__(self):
        super().__init__('watch_current')
        self.buf = []
        self.create_subscription(Float64MultiArray, '/motor_state', self.cb, 10)
        self.create_timer(PERIOD, self.show)
        print(f"{'I_L [A]':>9} {'I_R [A]':>9} {'F_implied [N]':>14}")

    def cb(self, msg):
        self.buf.append((msg.data[1], msg.data[6]))

    def show(self):
        if not self.buf:
            print('  waiting for /motor_state ...'); return
        il = sum(b[0] for b in self.buf) / len(self.buf)
        ir = sum(b[1] for b in self.buf) / len(self.buf)
        self.buf.clear()
        print(f'{il:9.3f} {ir:9.3f} {KT * (il + ir) / R:14.1f}')

def main():
    rclpy.init()
    try:
        rclpy.spin(Watch())
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()
