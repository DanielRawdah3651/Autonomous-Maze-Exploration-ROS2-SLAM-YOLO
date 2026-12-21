#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

def clamp(v, lo, hi): return max(lo, min(hi, v))

class AutoExplore(Node):
    def __init__(self):
        super().__init__("auto_explore")
        self.k = float(self.declare_parameter("speed_scale", 1.0).value)
        self.scan = None
        self.following = False
        self.wall = 0.7
        self.paused = False
        self.create_subscription(Bool, '/explore_pause', lambda m: setattr(self, 'paused', m.data), 10)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info(f"Auto explore started, speed_scale={self.k}")

    def sector(self, lo, hi):
        m = self.scan
        best = m.range_max
        for i, r in enumerate(m.ranges):
            a = math.degrees(m.angle_min + i * m.angle_increment)
            a = (a + 180) % 360 - 180
            if lo <= a <= hi and math.isfinite(r) and r >= m.range_min:
                best = min(best, r)
        return best

    def step(self):
        if self.scan is None: return
        if self.paused:
            return
        k = self.k
        front = self.sector(-25, 25)
        fr = self.sector(-70, -25)
        right = self.sector(-110, -70)
        cmd = Twist()
        d = min(right, fr * 0.707)
        if d < 1.2 or front < 0.8: self.following = True

        if front < 0.6:
            cmd.linear.x = -0.05 if front < 0.3 else 0.0
            cmd.angular.z = 1.0
        elif not self.following:
            cmd.linear.x = 0.25 * k
        elif d > 1.5:
            cmd.linear.x = 0.15 * k
            cmd.angular.z = -0.5 * k
        else:
            err = self.wall - d
            cmd.angular.z = clamp(1.6 * err, -1.0, 1.0)
            cmd.linear.x = 0.22 * k if front > 1.0 else 0.12 * k
        self.pub.publish(cmd)

def main():
    rclpy.init(); n = AutoExplore()
    try: rclpy.spin(n)
    finally:
        n.pub.publish(Twist()); n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__": main()
