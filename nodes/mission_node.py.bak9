#!/usr/bin/env python3
import math
from collections import deque
import numpy as np, cv2
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection2DArray

DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]
DNAME = "ENWS"

def clamp(v, lo, hi): return max(lo, min(hi, v))
def wrap(a): return math.atan2(math.sin(a), math.cos(a))

class Mission(Node):
    def __init__(self):
        super().__init__("mission_node")
        gp = lambda n, v: self.declare_parameter(n, v).value
        self.min_size = float(gp("min_size_px", 55.0))
        self.spin_min = float(gp("spin_min_px", 30.0))
        self.tol = float(gp("center_tol", 0.30))
        self.spin_tol = float(gp("spin_center_tol", 0.45))
        self.min_conf = float(gp("min_conf", 0.55))
        self.img_w = float(gp("image_width", 640.0))
        self.need = int(gp("confirm_frames", 2))
        self.settle = float(gp("settle_s", 1.5))
        self.spin_rate = float(gp("spin_rate", 0.4))
        self.brake_s = float(gp("brake_s", 0.8))
        self.red_px_min = int(gp("red_px_min", 400))
        self.target = str(gp("target", "Red"))
        self.odom_frame = str(gp("odom_frame", "odom"))
        self.base_frame = str(gp("base_frame", "base_link"))
        self.n_cells = int(gp("maze_cells", 5))
        self.cell_s = float(gp("cell_size", 1.6))
        self.off = float(gp("maze_offset", -4.0))
        self.start_x = float(gp("start_x", 0.0))
        self.start_y = float(gp("start_y", 0.0))
        self.open_range = float(gp("open_range", 1.1))
        self.speed = float(gp("drive_speed", 0.2))
        self.arrive_tol = float(gp("arrive_tol", 0.15))
        self.leg_timeout = float(gp("leg_timeout_s", 20.0))
        self.done, self.ignore, self.streak = set(), {}, {}
        self.visited, self.open, self.blocked = set(), {}, set()
        self.path, self.cur_cell = [], None
        self.img = self.scan = None
        self.state, self.resume_to, self.cur = "INIT", "GO", None
        self.t0 = self.leg_t0 = 0.0
        self.spin_acc, self.last_yaw = 0.0, 0.0
        self.pause = self.create_publisher(Bool, "/explore_pause", 10)
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cli = self.create_client(Trigger, "/capture")
        self.create_subscription(Detection2DArray, "/yolo/detections", self.on_det, 10)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.create_subscription(Image, "/camera", lambda m: setattr(self, "img", m), qos_profile_sensor_data)
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"Coverage mission ready. Target: {self.target}")

    def now(self): return self.get_clock().now().nanoseconds / 1e9

    def drive(self, v, w):
        c = Twist(); c.linear.x, c.angular.z = float(v), float(w); self.cmd.publish(c)

    def stop(self): self.cmd.publish(Twist())

    def pose(self):
        try:
            tf = self.tfbuf.lookup_transform(self.odom_frame, self.base_frame, Time())
        except Exception as e:
            self.get_logger().warning(f"no odom pose yet: {e}", throttle_duration_sec=5.0)
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (tf.transform.translation.x + self.start_x, tf.transform.translation.y + self.start_y, yaw)

    def in_grid(self, c): return 0 <= c[0] < self.n_cells and 0 <= c[1] < self.n_cells

    def cell_of(self, x, y):
        c = (int(math.floor((x - self.off) / self.cell_s)), int(math.floor((y - self.off) / self.cell_s)))
        return c if self.in_grid(c) else None

    def center_of(self, c):
        return (self.off + (c[0] + 0.5) * self.cell_s, self.off + (c[1] + 0.5) * self.cell_s)

    def front(self):
        m, best = self.scan, 9.9
        if m is None: return best
        for i, r in enumerate(m.ranges):
            a = wrap(m.angle_min + i * m.angle_increment)
            if abs(a) < 0.26 and math.isfinite(r) and r >= m.range_min:
                best = min(best, r)
        return best

    def sense(self, c, yaw):
        m, ops = self.scan, set()
        for d, (dx, dy) in enumerate(DIRS):
            a = math.atan2(dy, dx) - yaw
            best = 9.9
            for i, r in enumerate(m.ranges):
                ang = m.angle_min + i * m.angle_increment
                if abs(wrap(ang - a)) < 0.12 and math.isfinite(r) and r >= m.range_min:
                    best = min(best, r)
            if best > self.open_range: ops.add(d)
        self.open[c] = ops
        return ops

    def plan(self, cur):
        prev, dq = {cur: None}, deque([cur])
        while dq:
            c = dq.popleft()
            for d in self.open.get(c, ()):
                n = (c[0] + DIRS[d][0], c[1] + DIRS[d][1])
                if not self.in_grid(n) or n in prev or (c, n) in self.blocked: continue
                prev[n] = c
                if n not in self.visited:
                    path = [n]
                    while prev[path[-1]] not in (None, cur):
                        path.append(prev[path[-1]])
                    return path[::-1]
                dq.append(n)
        return None

    def red_pixels(self):
        m = self.img
        if m is None: return None
        ch = 3 if m.encoding in ("rgb8", "bgr8") else 4
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // ch, ch)[:, :m.width, :3]
        rgb = a if m.encoding in ("rgb8", "rgba8") else a[:, :, ::-1]
        hsv = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2HSV)
        h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        return int((((h <= 8) | (h >= 172)) & (s >= 190) & (v >= 50)).sum())

    def on_det(self, msg):
        if self.state not in ("SPIN", "GO"): return
        t, spin = self.now(), self.state == "SPIN"
        min_px, tol, need = (self.spin_min, self.spin_tol, 1) if spin else (self.min_size, self.tol, self.need)
        seen = set()
        for d in msg.detections:
            if not d.results: continue
            h = d.results[0].hypothesis
            try: cx = d.bbox.center.position.x
            except AttributeError: cx = d.bbox.center.x
            if h.class_id in self.done or self.ignore.get(h.class_id, 0) > t: continue
            if h.score < self.min_conf or d.bbox.size_x < min_px: continue
            if abs(cx / self.img_w - 0.5) > tol: continue
            seen.add(h.class_id)
        self.streak = {n: self.streak.get(n, 0) + 1 for n in seen}
        for n, c in self.streak.items():
            if c >= need:
                self.resume_to, self.cur, self.state, self.t0 = self.state, n, "SETTLE", t
                self.streak.clear(); self.stop()
                self.get_logger().info(f"Ball {n} seen{' during scan' if spin else ''}: stopping")
                return

    def resume(self):
        t, p = self.now(), self.pose()
        self.state = self.resume_to
        self.leg_t0 = self.t0 = t
        if self.state == "SPIN" and p: self.last_yaw = p[2]

    def arrive(self, c):
        self.visited.add(c); self.cur_cell = c
        self.state, self.t0 = "BRAKE", self.now()
        self.stop()
        self.get_logger().info(f"Arrived {c}: scanning ({len(self.visited)}/{self.n_cells ** 2} cells)")

    def tick(self):
        t, s = self.now(), self.state
        self.pause.publish(Bool(data=True))
        p = self.pose()
        if p:
            self.get_logger().info(f"DBG {s} x={p[0]:.2f} y={p[1]:.2f} yaw={math.degrees(p[2]):.0f} cell={self.cell_of(p[0], p[1])} path={self.path[:3]}", throttle_duration_sec=2.0)
        if s == "INIT":
            if p and self.scan is not None:
                c = self.cell_of(p[0], p[1])
                self.get_logger().info(f"Start pose x={p[0]:.2f} y={p[1]:.2f} yaw={math.degrees(p[2]):.0f} cell={c}")
                if c: self.arrive(c)
        elif s == "BRAKE":
            self.stop()
            if p and t - self.t0 >= self.brake_s:
                ops = self.sense(self.cur_cell, p[2])
                self.get_logger().info(f"Cell {self.cur_cell} open: {''.join(DNAME[d] for d in sorted(ops))}. 360 scan")
                self.state, self.t0, self.spin_acc, self.last_yaw = "SPIN", t, 0.0, p[2]
        elif s == "SPIN":
            if p is None: self.stop(); return
            self.spin_acc += wrap(p[2] - self.last_yaw); self.last_yaw = p[2]
            if abs(self.spin_acc) >= 2 * math.pi - 0.15 or t - self.t0 > 35.0:
                self.stop(); self.state = "PLAN"
            else:
                self.drive(0.0, self.spin_rate)
        elif s == "PLAN":
            self.stop()
            c = self.cell_of(p[0], p[1]) if p else self.cur_cell
            self.path = self.plan(c or self.cur_cell) or []
            if self.path:
                self.state, self.leg_t0 = "GO", t
                self.get_logger().info(f"Plan from {c}: {self.path}")
            else:
                self.state = "DONE"
                self.get_logger().info(f"*** Coverage complete: {len(self.visited)} cells scanned. {self.target} not found. ***")
        elif s == "GO":
            if p is None or not self.path: self.stop(); return
            tx, ty = self.center_of(self.path[0])
            dx, dy = tx - p[0], ty - p[1]
            if math.hypot(dx, dy) < self.arrive_tol:
                c = self.path.pop(0); self.leg_t0 = t
                if c not in self.visited: self.arrive(c)
                elif not self.path: self.state = "PLAN"
                return
            err = wrap(math.atan2(dy, dx) - p[2])
            moving = abs(err) < 0.35
            stuck = t - self.leg_t0 > self.leg_timeout or (moving and self.front() < 0.22)
            if stuck:
                c = self.cell_of(p[0], p[1]) or self.cur_cell
                self.blocked.add((c, self.path[0])); self.blocked.add((self.path[0], c))
                self.get_logger().warning(f"Stuck going {c} -> {self.path[0]}: marking blocked, replanning")
                self.stop(); self.state = "PLAN"; return
            self.drive(self.speed if moving else 0.0, clamp(1.5 * err, -0.8, 0.8))
        elif s == "SETTLE":
            self.stop()
            if t - self.t0 >= self.settle: self.settled()
        else:
            self.stop()

    def settled(self):
        if self.cur == self.target:
            n = self.red_pixels()
            if n is not None and n < self.red_px_min:
                self.get_logger().warning(f"Rejected {self.cur}: only {n} red pixels in view")
                self.ignore[self.cur] = self.now() + 30.0
                self.resume(); return
        if not self.cli.service_is_ready():
            self.get_logger().warning("/capture not ready", throttle_duration_sec=3.0); return
        self.state = "CAPTURING"
        self.cli.call_async(Trigger.Request()).add_done_callback(self.on_cap)

    def on_cap(self, fut):
        self.get_logger().info(f"Photo of {self.cur}: {fut.result().message}")
        self.done.add(self.cur)
        if self.cur == self.target:
            self.state = "FINISHED"
            self.get_logger().info(f"*** {self.target} BALL FOUND. Car stopped. ***")
        else:
            self.resume()

def main():
    rclpy.init(); n = Mission()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__": main()
