#!/usr/bin/env python3

import os
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

YOLO_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'yolo')
sys.path.insert(0, YOLO_DIR)
sys.path.insert(0, '/home/orangepi/arm_robot_ws/src/arm_vision')
os.environ['PYTHONPATH'] = '/home/orangepi/.local/lib/python3.10/site-packages:' + os.environ.get('PYTHONPATH', '')

from ultralytics import YOLO
from cs_试管_yolo检测 import run_detection
from arm_vision.transform_utils import load_homography, pixel_to_board


class VisionView(Node):
    def __init__(self, conf=0.20, iou=0.45, imgsz=640):
        super().__init__('vision_view')
        self.conf = conf
        self.iou = iou
        self.imgsz = imgsz
        self.bridge = CvBridge()
        self.model = YOLO(os.path.join(YOLO_DIR, 'yolo11n.pt'))
        self.h, _ = load_homography()
        self.frame = None
        self.create_subscription(Image, '/camera/image_raw', self.cb, 10)
        self.pub = self.create_publisher(Image, '/vision_view/annotated', 2)

    def cb(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def annotate(self, frame):
        h, w = frame.shape[:2]
        dets = run_detection(self.model, frame, 0, 0, w, h,
                             imgsz=self.imgsz, conf=self.conf, iou=self.iou,
                             device='cpu', max_det=128)
        vis = frame.copy()
        n_valid = 0
        for d in dets:
            x1, y1, x2, y2 = int(d['x1']), int(d['y1']), int(d['x2']), int(d['y2'])
            bx, by = pixel_to_board(d['x'], d['y'], self.h)
            valid = -15.0 <= bx <= 80.0 and -25.0 <= by <= 80.0
            n_valid += int(valid)
            color = (0, 255, 0) if valid else (0, 0, 255)
            cv2.rectangle(vis, (x1, y1), (x2, y2), color, 4)
            cv2.circle(vis, (int(d['x']), int(d['y'])), 8, color, -1)
            label = f"#{d['id']} {d['confidence']:.2f} board({bx:.1f},{by:.1f})"
            cv2.putText(vis, label, (x1, max(y1 - 10, 30)),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 3)
        cv2.putText(vis, f"det={len(dets)} valid={n_valid} conf={self.conf}",
                    (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 255, 255), 4)
        return vis


def main():
    conf = 0.20
    for i, a in enumerate(sys.argv):
        if a == '--conf' and i + 1 < len(sys.argv):
            conf = float(sys.argv[i + 1])
    rclpy.init()
    node = VisionView(conf=conf)
    node.get_logger().info(f'publishing annotated frames to /vision_view/annotated (conf={conf})')
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.frame is None:
            continue
        vis = node.annotate(node.frame)
        node.pub.publish(node.bridge.cv2_to_imgmsg(vis, 'bgr8'))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
