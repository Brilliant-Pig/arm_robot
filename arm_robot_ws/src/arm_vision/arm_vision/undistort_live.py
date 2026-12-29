#!/usr/bin/env python3
import cv2
import cv_bridge
import os
import rclpy
import select
import sys

import numpy as np
import yaml

from rclpy.node import Node
from sensor_msgs.msg import Image

CALIB_YAML = os.path.expanduser(
    '~/arm_robot_ws/calibration/camera_calibration.yaml')


def load_calibration(path=CALIB_YAML):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    mtx = np.array(cfg['camera_matrix']['data']).reshape(3, 3)
    dist = np.array(cfg['distortion_coefficients']['data'])
    return mtx, dist


class UndistortLive(Node):

    def __init__(self):
        super().__init__('undistort_live')
        self.bridge = cv_bridge.CvBridge()
        self.n_pub = 0
        self.mtx, self.dist = load_calibration()
        self.get_logger().info(
            '已加载标定: fx=%.1f fy=%.1f' % (self.mtx[0, 0], self.mtx[1, 1]))
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.on_image, 1)
        self.pub = self.create_publisher(
            Image, '/camera/image_undistorted', 1)
        self.printed = False

    def on_image(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            h, w = bgr.shape[:2]
            und = cv2.undistort(bgr, self.mtx, self.dist)
            out = self.bridge.cv2_to_imgmsg(und, encoding='bgr8')
            out.header = msg.header
            self.pub.publish(out)
            self.n_pub += 1
            if not self.printed and self.n_pub > 5:
                self.get_logger().info(
                    '正在发布 /camera/image_undistorted (%dx%d)' % (w, h))
                self.printed = True
        except Exception as e:
            self.get_logger().warn('undistort error: %s' % e)


def main():
    rclpy.init()
    node = UndistortLive()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        print('去畸变直播节点已启动, 查看: rqt_image_view 选择话题')
        print('  /camera/image_raw         原始')
        print('  /camera/image_undistorted 去畸变')
        print('回车 = 继续, q = 退出')
        while True:
            executor.spin_once(timeout_sec=0.05)
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            if ready:
                line = sys.stdin.readline()
                if not line:
                    break
                if line.strip().lower() in ('q', 'quit', 'exit'):
                    break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
