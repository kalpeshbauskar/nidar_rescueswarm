"""Bridge AI4ROS/yolo_ros DetectionArray messages to vision_msgs Detection2DArray.

Allows simulation/dual/mission.py and NIDAR dashboards to consume C++ ONNX
detections emitted by yolo_ros without altering mission controller schemas.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

try:
    from yolo_msgs.msg import DetectionArray
except ImportError as exc:  # pragma: no cover - runtime dependency check
    DetectionArray = None
    _YOLO_MSGS_IMPORT_ERROR = exc


class YoloRosBridgeNode(Node):
    """Converts yolo_msgs/DetectionArray into vision_msgs/Detection2DArray."""

    def __init__(self) -> None:
        super().__init__('yolo_ros_bridge')
        if DetectionArray is None:
            raise RuntimeError(
                'yolo_msgs package not sourced; build/source AI4ROS/yolo_ros first'
            ) from _YOLO_MSGS_IMPORT_ERROR

        self.declare_parameter('input_topic', '/yolo/rescue_0/detections')
        self.declare_parameter('output_topic', '/rescue_0/yolo/detections')
        self.declare_parameter('debug_image_topic', '/yolo/rescue_0/debug_image')
        self.declare_parameter('annotated_image_topic', '/rescue_0/yolo/image_annotated')
        self.declare_parameter('min_score', 0.35)
        self.declare_parameter('target_class', 'person')

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        dbg_topic = self.get_parameter('debug_image_topic').value
        ann_topic = self.get_parameter('annotated_image_topic').value
        self.min_score = float(self.get_parameter('min_score').value)
        self.target_class = str(self.get_parameter('target_class').value).strip().lower()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.det_pub = self.create_publisher(Detection2DArray, out_topic, 10)
        self.ann_pub = self.create_publisher(Image, ann_topic, 5)
        self.create_subscription(DetectionArray, in_topic, self._on_detections, qos)
        self.create_subscription(Image, dbg_topic, self._on_debug_image, qos)

        self.get_logger().info(f'Bridging {in_topic} -> {out_topic} (class={self.target_class!r}, min_score={self.min_score})')

    def _on_detections(self, msg: DetectionArray) -> None:
        out = Detection2DArray()
        out.header = msg.header
        for det in msg.detections:
            if float(det.score) < self.min_score:
                continue
            cls_name = (det.class_name or '').strip().lower()
            if self.target_class and cls_name not in (self.target_class, '0'):
                continue

            d2 = Detection2D()
            d2.header = msg.header
            d2.bbox.center.position.x = float(det.bbox.center.position.x)
            d2.bbox.center.position.y = float(det.bbox.center.position.y)
            d2.bbox.size_x = float(det.bbox.size.x)
            d2.bbox.size_y = float(det.bbox.size.y)

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(det.class_id)
            hyp.hypothesis.score = float(det.score)
            d2.results.append(hyp)
            out.detections.append(d2)

        self.det_pub.publish(out)

    def _on_debug_image(self, msg: Image) -> None:
        self.ann_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloRosBridgeNode()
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
