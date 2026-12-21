#!/usr/bin/env python3
import math, os, random, subprocess, time
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, TwistStamped
from tf2_ros import Buffer, TransformListener

AUTO_FINISH = False
FINISH_SCRIPT = os.path.expanduser("~/gz_yolo_project/scripts/finish_slam.sh")
NB8 = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


def plan(grid, start, inflate, min_cluster, reach, ignore):
    h, w = grid.shape
    sx, sy = start
    stats = {"frontier": 0, "clusters": 0}
    if not (0 <= sx < w and 0 <= sy < h):
        return None, None, stats
    occ = grid >= 50
    unk = grid < 0
    blocked = occ.copy()
    ys, xs = np.nonzero(occ)
    for dy in range(-inflate, inflate + 1):
        for dx in range(-inflate, inflate + 1):
            if dx * dx + dy * dy <= inflate * inflate:
                yy, xx = ys + dy, xs + dx
                m = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
                blocked[yy[m], xx[m]] = True
    blocked |= unk
    blocked[max(sy - 1, 0):sy + 2, max(sx - 1, 0):sx + 2] = False
    free = (grid >= 0) & (grid < 50)
    fr = np.zeros((h, w), dtype=bool)
    fr[1:-1, 1:-1] = free[1:-1, 1:-1] & (unk[2:, 1:-1] | unk[:-2, 1:-1] | unk[1:-1, 2:] | unk[1:-1, :-2])
    for ix, iy in ignore:
        fr[max(iy - reach, 0):iy + reach + 1, max(ix - reach, 0):ix + reach + 1] = False
    stats["frontier"] = int(fr.sum())
    label = np.zeros((h, w), dtype=np.int32)
    sizes = {}
    n = 0
    for y0, x0 in zip(*np.nonzero(fr)):
        if label[y0, x0]:
            continue
        n += 1
        label[y0, x0] = n
        q = deque([(x0, y0)])
        cnt = 0
        while q:
            x, y = q.popleft()
            cnt += 1
            for dx, dy in NB8:
                a, b = x + dx, y + dy
                if 0 <= a < w and 0 <= b < h and fr[b, a] and not label[b, a]:
                    label[b, a] = n
                    q.append((a, b))
        sizes[n] = cnt
    good = {k for k, v in sizes.items() if v >= min_cluster}
    stats["clusters"] = len(good)
    if not good:
        return None, None, stats
    gm = np.isin(label, list(good))
    near = np.zeros((h, w), dtype=bool)
    gy, gx = np.nonzero(gm)
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            if dx * dx + dy * dy <= reach * reach:
                yy, xx = gy + dy, gx + dx
                m = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
                near[yy[m], xx[m]] = True
    parent = {(sx, sy): None}
    q = deque([(sx, sy)])
    while q:
        x, y = q.popleft()
        if near[y, x]:
            path = []
            c = (x, y)
            while c is not None:
                path.append(c)
                c = parent[c]
            best, bd = None, 1e9
            for yy in range(max(y - reach, 0), min(y + reach + 1, h)):
                for xx in range(max(x - reach, 0), min(x + reach + 1, w)):
                    if gm[yy, xx]:
                        d = (xx - x) ** 2 + (yy - y) ** 2
                        if d < bd:
                            best, bd = (xx, yy), d
            return path[::-1], best, stats
        for dx, dy in NB8:
            a, b = x + dx, y + dy
            if 0 <= a < w and 0 <= b < h and (a, b) not in parent and not blocked[b, a]:
                if dx and dy and (blocked[y, a] or blocked[b, x]):
                    continue
                parent[(a, b)] = (x, y)
                q.append((a, b))
    return None, None, stats


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("auto_explore")
        self.k = float(self.declare_parameter("speed_scale", 1.0).value)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.map = None
        self.scan = None
        self.pub = None
        self.stamped = False
        self.t_start = time.monotonic()
        self.path = []
        self.last_plan = 0.0
        self.none_count = 0
        self.arrived = 0
        self.ignore = []
        self.t_ready = None
        self.driving = False
        self.done = False
        self.stuck_ref = None
        self.stuck_t = time.monotonic()
        self.recover_until = 0.0
        self.recover_turn = 1.0
        mq = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, mq)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"Frontier explorer v2 started, speed_scale={self.k}")

    def on_map(self, m):
        self.map = m

    def on_scan(self, s):
        self.scan = s

    def ensure_pub(self):
        if self.pub:
            return True
        types = {i.topic_type for i in self.get_subscriptions_info_by_topic("/cmd_vel")}
        waited = time.monotonic() - self.t_start
        if "geometry_msgs/msg/TwistStamped" in types:
            self.stamped = True
        elif "geometry_msgs/msg/Twist" in types or waited > 10.0:
            self.stamped = False
        else:
            return False
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, "/cmd_vel", 10)
        self.get_logger().info(f"cmd_vel type: {'TwistStamped' if self.stamped else 'Twist'}")
        return True

    def send(self, v, w):
        if self.stamped:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = "base_link"
            m.twist.linear.x = float(v)
            m.twist.angular.z = float(w)
        else:
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(w)
        self.pub.publish(m)

    def get_pose(self):
        try:
            t = self.tf_buf.lookup_transform("map", "base_link", Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def front_clearance(self):
        s = self.scan
        r = np.array(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        a = (a + math.pi) % (2 * math.pi) - math.pi
        r = np.where(np.isfinite(r) & (r > 0.05), r, 10.0)
        front = r[np.abs(a) < math.radians(25)].min()
        left = r[(a > math.radians(25)) & (a < math.radians(90))].mean()
        right = r[(a < -math.radians(25)) & (a > -math.radians(90))].mean()
        return front, left, right

    def replan(self, pose):
        m = self.map
        res = m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        start = (int((pose[0] - ox) / res), int((pose[1] - oy) / res))
        ign = [(int((px - ox) / res), int((py - oy) / res)) for px, py in self.ignore]
        reach = int(round(0.40 / res))
        cells, goal, st = plan(grid, start, max(1, int(round(0.25 / res))), 2, reach, ign)
        if cells is None:
            self.path = []
            self.none_count += 1
            self.get_logger().info(f"no path: frontier_cells={st['frontier']} clusters={st['clusters']} none_count={self.none_count}")
            return
        self.none_count = 0
        self.path = [(ox + (cx + 0.5) * res, oy + (cy + 0.5) * res) for cx, cy in cells]
        gw = (ox + (goal[0] + 0.5) * res, oy + (goal[1] + 0.5) * res)
        self.get_logger().info(f"goal=({gw[0]:.1f},{gw[1]:.1f}) path_cells={len(cells)} frontier_cells={st['frontier']}",
                               throttle_duration_sec=2.0)
        if len(cells) <= 3:
            self.arrived += 1
            if self.arrived >= 3:
                self.ignore.append(gw)
                self.arrived = 0
                self.get_logger().info(f"frontier near ({gw[0]:.1f},{gw[1]:.1f}) cleared, ignoring it")
        else:
            self.arrived = 0

    def tick(self):
        if self.done or not self.ensure_pub():
            return
        pose = self.get_pose()
        if self.map is None or self.scan is None or pose is None:
            self.get_logger().warning(f"waiting pose={pose is not None} map={self.map is not None} scan={self.scan is not None}",
                                      throttle_duration_sec=3.0)
            return
        now = time.monotonic()
        if self.t_ready is None:
            self.t_ready = now
        x, y, yaw = pose
        if now < self.recover_until:
            self.send(-0.12 * self.k, 0.6 * self.recover_turn * self.k)
            return
        if now - self.stuck_t > 4.0:
            if self.stuck_ref and math.hypot(x - self.stuck_ref[0], y - self.stuck_ref[1]) < 0.05 and self.path and self.driving:
                self.get_logger().warning("stuck, backing up")
                self.recover_until = now + 1.2
                self.recover_turn = random.choice([-1.0, 1.0])
                self.last_plan = 0.0
            self.stuck_ref = (x, y)
            self.stuck_t = now
        if now - self.last_plan > 1.0:
            self.replan(pose)
            self.last_plan = now
        if self.none_count >= 8 and now - self.t_ready > 30.0:
            self.send(0.0, 0.0)
            self.done = True
            self.get_logger().info("EXPLORATION COMPLETE: no reachable frontiers left. Run finish_slam.sh to save the map.")
            if AUTO_FINISH:
                subprocess.Popen(["bash", FINISH_SCRIPT])
            return
        if not self.path:
            self.send(0.0, 0.0)
            return
        target = self.path[-1]
        for p in self.path:
            if math.hypot(p[0] - x, p[1] - y) >= 0.5:
                target = p
                break
        err = math.atan2(target[1] - y, target[0] - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        front, left, right = self.front_clearance()
        if front < 0.30:
            self.driving = False
            self.send(-0.05 * self.k if front < 0.2 else 0.0, (0.8 if left > right else -0.8) * self.k)
            return
        self.driving = abs(err) <= 0.6
        if abs(err) > 0.6:
            self.send(0.0, clamp(1.5 * err, -1.0, 1.0) * self.k)
        else:
            v = 0.25 * (1.0 - abs(err) / 0.8)
            self.send(v * self.k, clamp(1.5 * err, -1.0, 1.0) * self.k)


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.pub:
                node.send(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()


if __name__ == "__main__":
    main()
