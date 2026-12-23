"""Real YOLO person detector.

Every box published here comes from running the trained network on the camera
picture. This file must never read config.json, the .sdf world or Gazebo poses:
none of those exist on the real drone. The same node runs in simulation and on
the Jetson; only the YAML file changes.
"""
import os
import sys
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

REPO = Path(os.environ.get('NIDAR_ROOT', Path.home() / 'nidar_rescueswarm'))
try:
    import torch
    from ultralytics import YOLO
except ImportError:
    for site in sorted((REPO / 'venv/lib').glob('python3*/site-packages')):
        sys.path.insert(0, str(site))
    import torch
    from ultralytics import YOLO


class YoloPersonNode(Node):
    def __init__(self):
        super().__init__('yolo_person_node')
        p = lambda name, default: self.declare_parameter(name, default).value
        model_path = Path(os.environ.get('NIDAR_MODEL') or p('model_path', 'models/nidar_aerial/person_best.pt')).expanduser()
        self.conf = float(p('confidence_threshold', 0.35))
        self.iou = float(p('iou_threshold', 0.45))
        self.imgsz = int(p('imgsz', 1280))       # 640 halves the picture and loses people at 25 m
        device = str(p('device', 'auto'))
        image_topic = p('image_topic', '/nidar/camera/image_raw')
        annotated_topic = p('annotated_image_topic', '/nidar/yolo/image_annotated')
        detections_topic = p('detections_topic', '/nidar/yolo/detections')

        if not model_path.is_absolute():
            model_path = REPO / model_path
        if not model_path.exists():              # stop loudly; never pretend to detect
            raise FileNotFoundError(f'YOLO model not found: {model_path}')
        if device in ('auto', 'cuda'):
            device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        self.device = device
        self.model = YOLO(str(model_path), task='detect')
        self.person_ids = [k for k, v in self.model.names.items() if v in ('person', 'item')] or [0]

        self.bridge = CvBridge()
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.det_pub = self.create_publisher(Detection2DArray, detections_topic, 5)
        self.img_pubs = [self.create_publisher(Image, annotated_topic, 1)]
        ns = self.get_namespace().strip('/')
        if ns:                                   # the RViz layout shows this topic
            self.img_pubs.append(self.create_publisher(Image, f'/{ns}/ssd/image_annotated', 1))
        self.create_subscription(Image, image_topic, self.on_image, qos)
        self.ms = None
        self.count = 0
        self.last_log = time.monotonic()
        self.get_logger().info(f'REAL YOLO detector: {model_path} on {device}, size {self.imgsz}, '
                               f'conf {self.conf}, camera {image_topic}')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        t0 = time.monotonic()
        res = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, iou=self.iou, classes=self.person_ids,
                                 device=self.device, verbose=False)[0]
        ms = (time.monotonic() - t0) * 1000
        self.ms = ms if self.ms is None else 0.9 * self.ms + 0.1 * ms

        out = Detection2DArray()
        out.header = msg.header                  # time of the PHOTO; the mission needs it for geotagging
        boxes = res.boxes.xyxy.cpu().numpy()
        scores = res.boxes.conf.cpu().numpy()
        for (x1, y1, x2, y2), score in zip(boxes, scores):
            d = Detection2D()
            d.header = msg.header
            d.bbox.center.position.x = float((x1 + x2) / 2)
            d.bbox.center.position.y = float((y1 + y2) / 2)
            d.bbox.size_x = float(x2 - x1)
            d.bbox.size_y = float(y2 - y1)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = '0'
            h.hypothesis.score = float(score)
            d.results.append(h)
            out.detections.append(d)
        self.det_pub.publish(out)
        self.count += 1

        if any(pub.get_subscription_count() for pub in self.img_pubs):
            for (x1, y1, x2, y2), score in zip(boxes.astype(int), scores):
                cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 60), 2)
                cv2.putText(frame, f'person {score:.2f}', (int(x1), max(12, int(y1) - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 60), 1, cv2.LINE_AA)
            cv2.putText(frame, f'YOLO {self.ms:.0f} ms | {len(boxes)} seen', (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 240, 255), 2, cv2.LINE_AA)
            img = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            img.header = msg.header
            for pub in self.img_pubs:
                pub.publish(img)
        if time.monotonic() - self.last_log > 10:
            self.last_log = time.monotonic()
            self.get_logger().info(f'{self.count} pictures checked, {self.ms:.0f} ms each, {len(boxes)} people in the last one')


def main(args=None):
    rclpy.init(args=args)
    node = YoloPersonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
