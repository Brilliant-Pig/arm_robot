#!/usr/bin/env python3
import cv_bridge
import cv2
import os
import rclpy
import select
import sys
import threading

from rclpy.node import Node
from sensor_msgs.msg import Image

PATTERN_COLS = 9
PATTERN_ROWS = 9
PATTERN_SIZE = (PATTERN_COLS, PATTERN_ROWS)


def detect_corners(img_bgr, pattern_size=PATTERN_SIZE):
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, pattern_size)
    if not found:
        found, corners = cv2.findChessboardCornersSB(
            gray, pattern_size, flags=cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
        flags = (cv2.CALIB_CB_ADAPTIVE_THRESH
                 | cv2.CALIB_CB_NORMALIZE_IMAGE
                 | cv2.CALIB_CB_FAST_CHECK)
        found, corners = cv2.findChessboardCorners(gray, pattern_size,
                                                   flags=flags)
        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                        30, 0.001)
            corners = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1), criteria)
    return found, corners, gray


def sharpness_score(gray):
    lap = cv2.Laplacian(gray, cv2.CV_64F)
    return float(lap.var())


def board_coverage_ratio(corners, img_size):
    xs = corners[:, 0, 0]
    ys = corners[:, 0, 1]
    min_x, max_x = float(xs.min()), float(xs.max())
    min_y, max_y = float(ys.min()), float(ys.max())
    area = (max_x - min_x) * (max_y - min_y)
    return area / float(img_size[0] * img_size[1])


def analyze_image(img_bgr):
    reasons = []
    found, corners, gray = detect_corners(img_bgr)
    if not found:
        return False, ['未检测到 %dx%d 内角点' % (PATTERN_COLS, PATTERN_ROWS)]
    sharp = sharpness_score(gray)
    if sharp < 40.0:
        reasons.append('画面偏糊 (Laplacian=%.1f < 40)' % sharp)
    coverage = board_coverage_ratio(corners, gray.shape)
    if coverage < 0.10:
        reasons.append('棋盘格太小 (覆盖率=%.2f < 0.10)' % coverage)
    if coverage > 0.95:
        reasons.append('棋盘格超出画面 (覆盖率=%.2f)' % coverage)
    ok = not reasons
    return ok, reasons


class CaptureCheckerboard(Node):

    def __init__(self):
        super().__init__('capture_checkerboard')
        self.bridge = cv_bridge.CvBridge()
        self.images_dir = os.path.expanduser(
            '~/arm_robot_ws/calibration/images')
        os.makedirs(self.images_dir, exist_ok=True)
        self.latest_bgr = None
        self.lock = threading.Lock()
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.on_image, 1)
        self.counter = self._next_index()
        self.passed = 0
        self.failed = 0

    def _next_index(self):
        names = [f for f in os.listdir(self.images_dir)
                 if f.lower().endswith('.png')
                 or f.lower().endswith('.jpg')]
        nums = []
        for n in names:
            stem = os.path.splitext(n)[0]
            if stem.isdigit():
                nums.append(int(stem))
        return (max(nums) + 1) if nums else 1

    def on_image(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self.lock:
                self.latest_bgr = bgr
        except Exception:
            self.get_logger().warn('frame convert failed')

    def grab(self):
        with self.lock:
            if self.latest_bgr is None:
                return None
            return self.latest_bgr.copy()

    def save_frame(self):
        frame = self.grab()
        if frame is None:
            print('[!] 还没收到图像，请确认相机节点在运行。')
            return
        idx = self.counter
        path = os.path.join(self.images_dir, '%03d.png' % idx)
        ok, reasons = analyze_image(frame)
        cv2.imwrite(path, frame)
        if ok:
            self.passed += 1
            print('PASS  第 %03d 张已保存 -> %s' % (idx, path))
        else:
            self.failed += 1
            print('FAIL  第 %03d 张已保存 -> %s' % (idx, path))
            for r in reasons:
                print('      - %s' % r)
            print('      建议重摆棋盘格后按回车重拍。')
        print('      当前统计: PASS=%d  FAIL=%d  (目标15~25张)' % (
            self.passed, self.failed))
        self.counter += 1


def main():
    rclpy.init()
    node = CaptureCheckerboard()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        print('==========================================')
        print('棋盘格采集节点已启动')
        print('  内角点: %dx%d (10x10格子对应9x9内角点)' % PATTERN_SIZE)
        print('  保存目录: %s' % node.images_dir)
        print('  按键: 回车 = 存一张   q = 退出')
        print('==========================================')
        while True:
            executor.spin_once(timeout_sec=0.05)
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            if ready:
                line = sys.stdin.readline()
                if not line:
                    break
                line = line.strip().lower()
                if line in ('q', 'quit', 'exit'):
                    break
                node.save_frame()
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        print('结束。收集到 %d 张候选图片。' % (node.passed + node.failed))
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
