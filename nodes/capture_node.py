#!/usr/bin/env python3
import os, time
import numpy as np, cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

def to_bgr(msg):
    buf = np.frombuffer(msg.data, np.uint8)
    ch = 3 if msg.encoding in ("rgb8", "bgr8") else 4
    img = buf.reshape(msg.height, msg.step // ch, ch)[:, :msg.width]
    if msg.encoding == "rgb8": return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if msg.encoding == "rgba8": return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if msg.encoding == "bgra8": return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    return np.ascontiguousarray(img)

class Capture(Node):
    def __init__(self):
        super().__init__("capture_node")
        self.raw = self.ann = None
        self.dir = os.path.expanduser("~/gz_yolo_project/captures"); os.makedirs(self.dir, exist_ok=True)
        self.create_subscription(Image, "/camera", lambda m: setattr(self, "raw", m), qos_profile_sensor_data)
        self.create_subscription(Image, "/yolo/image_annotated", lambda m: setattr(self, "ann", m), qos_profile_sensor_data)
        self.create_service(Trigger, "/capture", self.srv)
        self.get_logger().info(f"Ready. Saving to {self.dir}")

    def srv(self, req, res):
        t = time.strftime("%Y%m%d_%H%M%S")
        saved = []
        for tag, m in (("raw", self.raw), ("yolo", self.ann)):
            if m is not None:
                p = f"{self.dir}/{t}_{tag}.jpg"; cv2.imwrite(p, to_bgr(m)); saved.append(p)
        res.success, res.message = bool(saved), ", ".join(saved) or "no image received yet"
        self.get_logger().info(res.message)
        return res

def main():
    rclpy.init(); n = Capture()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__": main()
