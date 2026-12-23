#!/usr/bin/env python3
"""Person detector: camera picture in, YOLO boxes out. Cuts the picture into
640-pixel tiles so that small, far-away people keep their full detail."""
import math
import os
import time
import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

# Keep only the newest picture, so detection never falls behind
NEWEST_ONLY = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
SIZE = 640  # the model was trained on 640 x 640 images


class PersonDetector:
    def __init__(self, model_path, min_score):
        self.min_score = min_score
        self.session = ort.InferenceSession(
            model_path,
            providers=['CUDAExecutionProvider', 'CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name

    def tile(self, bgr, left, top):
        """Boxes found in one 640 x 640 tile, in whole-picture pixels."""
        piece = bgr[top:top + SIZE, left:left + SIZE]
        canvas = np.full((SIZE, SIZE, 3), 114, np.uint8)
        canvas[:piece.shape[0], :piece.shape[1]] = piece
        blob = canvas[:, :, ::-1].transpose(2, 0, 1)[None]
        blob = np.ascontiguousarray(blob, np.float32) / 255.0
        # Output is 5 rows x 8400 candidates: centre x, centre y, w, h, score
        rows = self.session.run(None, {self.input_name: blob})[0][0].T
        rows = rows[rows[:, 4] >= self.min_score]
        return [[float(cx - w / 2 + left), float(cy - h / 2 + top),
                 float(w), float(h), float(s)] for cx, cy, w, h, s in rows]

    def detect(self, bgr):
        """Return a list of (x1, y1, x2, y2, score) in image pixels."""
        h, w = bgr.shape[:2]
        found = [b for top in starts(h) for left in starts(w)
                 for b in self.tile(bgr, left, top)]
        # Remove overlapping boxes that describe the same person
        keep = cv2.dnn.NMSBoxes([b[:4] for b in found], [b[4] for b in found],
                                self.min_score, 0.45)
        return [(b[0], b[1], b[0] + b[2], b[1] + b[3], b[4])
                for b in (found[i] for i in np.array(keep).flatten())]


def starts(length, overlap=100):
    """Left/top edges of tiles that cover the length with some overlap."""
    if length <= SIZE:
        return [0]
    n = math.ceil((length - overlap) / (SIZE - overlap))
    return [round(i * (length - SIZE) / (n - 1)) for i in range(n)]


class JetsonPersonNode(Node):
    def __init__(self):
        super().__init__('jetson_person_node')
        default = os.path.expanduser(
            '~/nidar_rescueswarm/models/yolo_ros/nidar_person_yolo26s.onnx')
        model = self.declare_parameter('model_path', default).value
        score = self.declare_parameter('min_score', 0.40).value
        image_topic = self.declare_parameter(
            'image_topic', '/camera/image_raw').value
        out_topic = self.declare_parameter(
            'detections_topic', '/nidar/detections').value
        self.detector = PersonDetector(model, score)
        self.get_logger().info(
            f'Running on: {self.detector.session.get_providers()[0]}')
        self.pub = self.create_publisher(Detection2DArray, out_topic, 10)
        self.create_subscription(
            Image, image_topic, self.on_image, NEWEST_ONLY)

    def on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().error(f'Unsupported encoding {msg.encoding}')
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        t0 = time.monotonic()
        out = Detection2DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = f'camera|{msg.width}x{msg.height}'
        for x1, y1, x2, y2, score in self.detector.detect(img):
            det = Detection2D()
            det.header = out.header
            det.bbox.center.position.x = float((x1 + x2) / 2)
            det.bbox.center.position.y = float((y1 + y2) / 2)
            det.bbox.size_x = float(x2 - x1)
            det.bbox.size_y = float(y2 - y1)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = '0'
            hyp.hypothesis.score = score
            det.results.append(hyp)
            out.detections.append(det)
        self.pub.publish(out)
        self.get_logger().info(
            f'{len(out.detections)} person(s), '
            f'{1000 * (time.monotonic() - t0):.0f} ms per picture', throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = JetsonPersonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
