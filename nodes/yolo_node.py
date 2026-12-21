#!/usr/bin/env python3
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from ultralytics import YOLO

COLORS = {"Orange": (0,140,255), "Pink": (180,105,255), "Purple": (200,0,160),
          "Red": (0,0,255), "Yellow": (0,255,255), "White": (255,255,255)}

class YoloNode(Node):
    def __init__(self):
        super().__init__("yolo_node")
        self.declare_parameter("model", "/home/danie/gz_yolo_project/models/best_openvino_model")
        self.declare_parameter("image_topic", "/camera")
        self.declare_parameter("conf", 0.4)
        self.declare_parameter("imgsz", 416)
        self.declare_parameter("max_hz", 5.0)
        p = lambda n: self.get_parameter(n).value
        self.model = YOLO(p("model"), task="detect")
        self.conf, self.imgsz = float(p("conf")), int(p("imgsz"))
        self.min_dt = 1.0 / float(p("max_hz"))
        self.last = 0.0
        self.sub = self.create_subscription(Image, p("image_topic"), self.cb, qos_profile_sensor_data)
        self.pub_img = self.create_publisher(Image, "/yolo/image_annotated", 1)
        self.pub_det = self.create_publisher(Detection2DArray, "/yolo/detections", 10)
        self.get_logger().info(f"Listening on {p('image_topic')} | model {p('model')} | {self.imgsz}px @ {p('max_hz')} Hz")

    def to_bgr(self, msg):
        buf = np.frombuffer(msg.data, np.uint8)
        if msg.encoding in ("rgb8", "bgr8"):
            img = buf.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
            return img if msg.encoding == "bgr8" else cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        if msg.encoding in ("rgba8", "bgra8"):
            img = buf.reshape(msg.height, msg.step // 4, 4)[:, :msg.width]
            return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if msg.encoding == "rgba8" else cv2.COLOR_BGRA2BGR)
        raise ValueError(f"unsupported encoding {msg.encoding}")

    def from_bgr(self, img, header):
        out = Image()
        out.header, out.height, out.width = header, img.shape[0], img.shape[1]
        out.encoding, out.is_bigendian, out.step = "bgr8", 0, img.shape[1] * 3
        out.data = img.tobytes()
        return out

    def cb(self, msg):
        now = time.time()
        if now - self.last < self.min_dt:
            return
        self.last = now
        try:
            frame = np.ascontiguousarray(self.to_bgr(msg))
        except Exception as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        r = self.model(frame, imgsz=self.imgsz, conf=self.conf, verbose=False, device="xpu")[0]
        arr = Detection2DArray(); arr.header = msg.header
        for b in r.boxes:
            x1, y1, x2, y2 = map(int, b.xyxy[0].tolist())
            name, score = r.names[int(b.cls)], float(b.conf)
            d = Detection2D(); d.header = msg.header
            cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            try:
                d.bbox.center.position.x, d.bbox.center.position.y = cx, cy
            except AttributeError:
                d.bbox.center.x, d.bbox.center.y = cx, cy
            d.bbox.size_x, d.bbox.size_y = float(x2 - x1), float(y2 - y1)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = name, score
            d.results.append(h)
            arr.detections.append(d)
            col = COLORS.get(name, (0, 255, 0))
            cv2.rectangle(frame, (x1, y1), (x2, y2), col, 2)
            cv2.putText(frame, f"{name} {score:.2f}", (x1, max(y1 - 6, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        self.pub_det.publish(arr)
        self.pub_img.publish(self.from_bgr(frame, msg.header))

def main():
    rclpy.init()
    node = YoloNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
