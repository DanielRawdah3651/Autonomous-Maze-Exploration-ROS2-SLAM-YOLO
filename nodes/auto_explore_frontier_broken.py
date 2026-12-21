#!/usr/bin/env python3
import math, os, time, subprocess
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_ros import Buffer, TransformListener

def clamp(v, lo, hi): return max(lo, min(hi, v))
def yaw_of(q): return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

class Explorer(Node):
    def __init__(self):
        super().__init__("auto_explore")
        self.k = float(self.declare_parameter("speed_scale", 3.0).value)
        self.vmax = 0.25 * self.k
        self.inflate = 0.22
        self.min_cluster = 5
        self.scan = None; self.odom = None; self.map = None
        self.tfbuf = Buffer(); self.tfl = TransformListener(self.tfbuf, self)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", m), 10)
        mq = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), mq)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.blacklist = []
        self.goal = None; self.path = []; self.goal_t0 = 0.0
        self.empty = 0; self.next_plan = 0.0
        self.t_start = time.time()
        self.last_pos = None; self.last_move_t = time.time()
        self.backup_until = 0.0
        self.done = False
        self.create_timer(0.1, self.step)
        self.get_logger().info(f"Frontier explorer started, speed_scale={self.k}")

    def on_scan(self, m):
        self.scan = m
        r = np.array(m.ranges, dtype=np.float32)
        a = np.degrees(m.angle_min + np.arange(len(r)) * m.angle_increment)
        self.sc_a = (a + 180) % 360 - 180
        r[~np.isfinite(r)] = m.range_max
        r[r < m.range_min] = m.range_max
        self.sc_r = r

    def sector(self, lo, hi):
        mask = (self.sc_a >= lo) & (self.sc_a <= hi)
        return float(self.sc_r[mask].min()) if mask.any() else 10.0

    def get_pose(self):
        if self.odom is None: return None
        try:
            t = self.tfbuf.lookup_transform("map", self.odom.header.frame_id, Time())
        except Exception:
            return None
        tr = t.transform; ty = yaw_of(tr.rotation)
        p = self.odom.pose.pose; px, py = p.position.x, p.position.y
        c, s = math.cos(ty), math.sin(ty)
        return (tr.translation.x + c*px - s*py, tr.translation.y + s*px + c*py, ty + yaw_of(p.orientation))

    def plan(self, pose):
        m = self.map; w, h = m.info.width, m.info.height; res = m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        g = np.array(m.data, dtype=np.int8).reshape(h, w)
        unk = g < 0; occ = g >= 50; free = (g >= 0) & (g < 50)
        r = int(math.ceil(self.inflate / res))
        pad = np.pad(occ, r); bad = np.zeros_like(occ)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx*dx + dy*dy <= r*r:
                    bad |= pad[r+dy:r+dy+h, r+dx:r+dx+w]
        allowed = free & ~bad
        un = np.pad(unk, 1)
        nb = un[:-2, 1:-1] | un[2:, 1:-1] | un[1:-1, :-2] | un[1:-1, 2:]
        front = (free & nb).ravel().tolist()
        al = allowed.ravel().tolist()
        sx = int((pose[0] - ox) / res); sy = int((pose[1] - oy) / res)
        if not (0 <= sx < w and 0 <= sy < h): return None
        s = sy * w + sx; al[s] = True
        dist = [-1] * (w * h); par = [-1] * (w * h); dist[s] = 0
        dq = deque([s])
        while dq:
            i = dq.popleft(); y, x = divmod(i, w); d = dist[i] + 1
            for j, ok in ((i-1, x > 0), (i+1, x < w-1), (i-w, y > 0), (i+w, y < h-1)):
                if ok and al[j] and dist[j] < 0:
                    dist[j] = d; par[j] = i; dq.append(j)
        cells = {i for i in range(w*h) if front[i] and dist[i] >= 0}
        seen = set(); clusters = []
        for c0 in cells:
            if c0 in seen: continue
            comp = []; st = [c0]; seen.add(c0)
            while st:
                i = st.pop(); comp.append(i); y, x = divmod(i, w)
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        yy, xx = y + dy, x + dx
                        if 0 <= yy < h and 0 <= xx < w:
                            j = yy * w + xx
                            if j in cells and j not in seen:
                                seen.add(j); st.append(j)
            if len(comp) >= self.min_cluster:
                clusters.append(comp)
        def world(i):
            y, x = divmod(i, w)
            return (ox + (x + 0.5) * res, oy + (y + 0.5) * res)
        cands = []
        for comp in clusters:
            best = min(comp, key=lambda i: dist[i]); bw = world(best)
            if any(math.hypot(bw[0]-b[0], bw[1]-b[1]) < 0.7 for b in self.blacklist): continue
            near_prev = self.goal is not None and any(
                math.hypot(world(i)[0]-self.goal[0], world(i)[1]-self.goal[1]) < 0.6 for i in comp[:50])
            cands.append((not near_prev, dist[best], best))
        if not cands: return None
        cands.sort()
        best = cands[0][2]
        path = []; i = best
        while i != -1:
            path.append(world(i)); i = par[i]
        path.reverse()
        return world(best), path

    def drive(self, v, w):
        c = Twist(); c.linear.x = float(v); c.angular.z = float(w); self.pub.publish(c)

    def finish(self):
        self.drive(0, 0); self.done = True
        self.get_logger().info("EXPLORATION COMPLETE - no reachable frontiers left. Saving map...")
        d = os.path.expanduser("~/gz_yolo_project/maps"); os.makedirs(d, exist_ok=True)
        base = os.path.join(d, "room_" + time.strftime("%Y%m%d_%H%M%S"))
        try:
            subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", base,
                            "--ros-args", "-p", "save_map_timeout:=10.0"], timeout=40)
            self.get_logger().info(f"Map saved: {base}.pgm / .yaml")
        except Exception as e:
            self.get_logger().error(f"Map save failed: {e}")

    def blacklist_goal(self, why):
        if self.goal:
            self.blacklist.append(self.goal)
            self.get_logger().info(f"Goal ({self.goal[0]:.2f},{self.goal[1]:.2f}) done/skipped: {why}. Blacklist={len(self.blacklist)}")
        self.goal = None; self.path = []; self.next_plan = 0.0

    def step(self):
        if self.done or self.scan is None or not hasattr(self, "sc_r"): return
        now = time.time()
        if now - self.t_start < 8.0:
            self.drive(0.0, 0.8); return
        pose = self.get_pose()
        if pose is None or self.map is None:
            self.get_logger().warning(f"waiting: pose={pose is not None} map={self.map is not None}", throttle_duration_sec=3.0)
            self.drive(0, 0); return
        x, y, yaw = pose
        self.get_logger().info(f"pose=({x:.2f},{y:.2f}) goal={self.goal} empty={self.empty}", throttle_duration_sec=3.0)
        self.get_logger().info(f"pose=({x:.2f},{y:.2f}) goal={self.goal} empty={self.empty}", throttle_duration_sec=3.0)
        front = self.sector(-25, 25); left = self.sector(25, 90); right = self.sector(-90, -25)

        if now < self.backup_until:
            self.drive(-0.1, 0.0); return
        if self.goal is not None:
            if math.hypot(self.goal[0]-x, self.goal[1]-y) < 0.6:
                self.blacklist_goal("reached")
            elif now - self.goal_t0 > 60:
                self.blacklist_goal("timeout"); self.backup_until = now + 1.5; return
            else:
                if self.last_pos is None or math.hypot(x-self.last_pos[0], y-self.last_pos[1]) > 0.15:
                    self.last_pos = (x, y); self.last_move_t = now
                elif now - self.last_move_t > 10:
                    self.blacklist_goal("stuck"); self.backup_until = now + 1.5
                    self.last_pos = None; return

        if now >= self.next_plan or not self.path:
            self.next_plan = now + 3.0
            res = self.plan(pose)
            if res is None:
                self.empty += 1; self.goal = None; self.path = []
                self.get_logger().info(f"No reachable frontier ({self.empty}/3)")
                if self.empty >= 3: self.finish()
                else: self.drive(0, 0)
                return
            self.empty = 0
            goal, path = res
            if self.goal is None or math.hypot(goal[0]-self.goal[0], goal[1]-self.goal[1]) > 0.6:
                self.goal_t0 = now; self.last_pos = None
                self.get_logger().info(f"New goal ({goal[0]:.2f},{goal[1]:.2f}), path {len(path)} cells")
            self.goal, self.path = goal, path

        if front < 0.45:
            self.drive(-0.05 if front < 0.28 else 0.0, 1.0 if left > right else -1.0); return
        near = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0]-x, self.path[i][1]-y))
        tgt = self.path[-1]
        for i in range(near, len(self.path)):
            if math.hypot(self.path[i][0]-x, self.path[i][1]-y) >= 0.6:
                tgt = self.path[i]; break
        err = wrap(math.atan2(tgt[1]-y, tgt[0]-x) - yaw)
        w = clamp(2.0 * err, -1.2, 1.2)
        v = self.vmax * max(0.0, math.cos(err)) if abs(err) < 1.0 else 0.0
        v = min(v, max(0.0, (front - 0.4) * 1.5))
        self.drive(v, w)

def main():
    rclpy.init(); n = Explorer()
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        n.drive(0, 0); n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__ == "__main__": main()
