#!/usr/bin/env python3
import cv2
import cv_bridge
import os
import rclpy
import select
import sys
import time

import numpy as np
import yaml

from rclpy.node import Node
from sensor_msgs.msg import Image

from arm_vision.undistort_live import load_calibration

GRID_MM = 10.0
CALIB_YAML = os.path.expanduser(
    '~/arm_robot_ws/calibration/camera_calibration.yaml')
OUT_YAML = os.path.expanduser(
    '~/arm_robot_ws/calibration/workspace_homography.yaml')
OUT_PNG = os.path.expanduser(
    '~/arm_robot_ws/calibration/plane_mapping.png')


PATTERN = (9, 9)


def fast_detect(img_bgr):
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    s = 2
    small = cv2.resize(gray, None, fx=1.0 / s, fy=1.0 / s,
                       interpolation=cv2.INTER_AREA)
    found, corners = cv2.findChessboardCornersSB(small, PATTERN)
    if not found:
        found, corners = cv2.findChessboardCornersSB(
            small, PATTERN, flags=cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
        return False, None, gray
    corners = (corners.reshape(-1, 2) * s).astype(np.float32)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                30, 0.001)
    corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
    return True, corners.reshape(-1, 1, 2), gray


def nearest_axes(pts):
    vecs = []
    for k, p in enumerate(pts):
        dd = np.sum((pts - p) ** 2, axis=1)
        dd[k] = np.inf
        j = int(np.argmin(dd))
        v = pts[j] - p
        nrm = float(np.linalg.norm(v))
        if nrm > 0.1:
            vecs.append(v / nrm)
    v = np.array(vecs)
    flip = (v[:, 0] < 0) | ((np.abs(v[:, 0]) < 1e-9) & (v[:, 1] < 0))
    v[flip] = -v[flip]

    def kmeans2(seed1, seed2):
        c1, c2 = seed1, seed2
        for _ in range(30):
            d = np.c_[v @ c1, v @ c2]
            grp1 = d[:, 0] >= d[:, 1]
            if not grp1.any() or grp1.all():
                break
            n1 = v[grp1]
            n2 = v[~grp1]
            c1 = n1.mean(0)
            c2 = n2.mean(0)
            n1n = np.linalg.norm(c1)
            n2n = np.linalg.norm(c2)
            if n1n < 1e-9 or n2n < 1e-9:
                break
            c1 /= n1n
            c2 /= n2n
        return c1, c2

    c1, c2 = kmeans2(v[0], v[len(v) // 2])
    if abs(float(c1 @ c2)) > 0.4:
        c1, c2 = kmeans2(v[len(v) // 2], v[len(v) // 3])
    if c2[1] < 0:
        c2 = -c2
    return c1 / np.linalg.norm(c1), c2 / np.linalg.norm(c2)


def assign_grid(pts, ncol=9, nrow=9):
    n = len(pts)
    d2 = np.sum((pts[:, None] - pts[None, :]) ** 2, axis=2)
    d2 += np.eye(n) * 1e12
    step = float(np.sqrt(np.median(d2.min(axis=1))))
    lo, hi = step * 0.7, step * 1.3
    angs = []
    for i in range(n):
        sel = np.where((d2[i] > lo * lo) & (d2[i] < hi * hi))[0]
        for j in sel:
            dy = pts[j, 1] - pts[i, 1]
            dx = pts[j, 0] - pts[i, 0]
            angs.append(np.degrees(np.arctan2(dy, dx)) % 180)
    if len(angs) < n:
        return None
    hist, bins = np.histogram(np.array(angs), bins=180, range=(0, 180))
    cand = np.argsort(hist)[::-1][:8]
    best = None
    for bi in cand:
        th0 = bins[bi] + 0.5
        for sep in (0, 90):
            th = (th0 + sep) % 180
            e1 = np.array([np.cos(np.radians(th)), np.sin(np.radians(th))])
            e2 = np.array([-e1[1], e1[0]])
            t1 = pts @ e1
            t2 = pts @ e2
            if t1.max() - t1.min() < t2.max() - t2.min():
                e1, e2 = e2, e1
                t1, t2 = t2, t1
            c = np.round((t1 - t1.min()) / step).astype(int)
            r = np.round((t2 - t2.min()) / step).astype(int)
            if not np.all((c >= 0) & (c < ncol) & (r >= 0) & (r < nrow)):
                continue
            if len(np.unique(c)) != ncol or len(np.unique(r)) != nrow:
                continue
            if len(set(zip(c.tolist(), r.tolist()))) != ncol * nrow:
                continue
            obj = np.c_[c * GRID_MM, r * GRID_MM].astype(np.float32)
            h, _ = cv2.findHomography(obj.reshape(-1, 1, 2),
                                      pts.reshape(-1, 1, 2), 0)
            if h is None:
                continue
            proj = cv2.perspectiveTransform(obj.reshape(-1, 1, 2),
                                            h).reshape(-1, 2)
            rms = float(np.mean(np.sum((proj - pts) ** 2, axis=1)))
            if best is None or rms < best[0]:
                best = (rms, obj)
    return None if best is None else best[1]


def best_grid_perm(pts_base, ncol=9, nrow=9):
    del ncol, nrow
    obj = assign_grid(pts_base)
    if obj is None:
        return None
    h, mask = cv2.findHomography(obj.reshape(-1, 1, 2),
                                 pts_base.reshape(-1, 1, 2), 0)
    if h is None:
        return None
    proj = cv2.perspectiveTransform(obj.reshape(-1, 1, 2),
                                    h).reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((proj - pts_base) ** 2, axis=1))))
    return rms, h, obj


def make_homography(img_bgr, mtx, dist):
    found, corners, gray = fast_detect(img_bgr)
    if not found:
        return None, None, None, None, '未检测到 9x9 内角点'

    c = corners.reshape(-1, 2).astype(np.float32)
    cu = cv2.undistortPoints(c, mtx, dist, P=mtx).reshape(-1, 2)

    fit = best_grid_perm(cu)
    if fit is None:
        return None, None, None, None, '网格对应匹配失败'
    err_px, h, obj_used = fit
    hi = np.linalg.inv(np.asarray(h))
    back = cv2.perspectiveTransform(cu.reshape(-1, 1, 2),
                                    hi).reshape(-1, 2)
    err_mm = float(np.mean(np.linalg.norm(back - obj_used, axis=1)))
    return h, cu, c, (err_px, err_mm), None


def draw_annotation(img_bgr, corners, h, title):
    vis = img_bgr.copy()
    c = corners.reshape(-1, 1, 2).astype(np.float32)
    cv2.drawChessboardCorners(vis, (9, 9), c, True)
    origin = cv2.perspectiveTransform(
        np.array([[[0, 0]]], np.float32), h).reshape(-1, 2)[0]
    tip_x = cv2.perspectiveTransform(
        np.array([[[80, 0]]], np.float32), h).reshape(-1, 2)[0]
    tip_y = cv2.perspectiveTransform(
        np.array([[[0, 80]]], np.float32), h).reshape(-1, 2)[0]
    ox, oy = map(int, origin)
    cv2.arrowedLine(vis, (ox, oy), (int(tip_x[0]), int(tip_y[1])),
                    (0, 200, 0), 2)
    cv2.arrowedLine(vis, (ox, oy), (int(tip_y[0]), int(tip_y[1])),
                    (0, 0, 220), 2)
    cv2.circle(vis, (ox, oy), 6, (0, 255, 255), -1)
    cv2.putText(vis, title, (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.2,
                (0, 255, 0), 2)
    return vis


class HomographyCalibration(Node):

    def __init__(self):
        super().__init__('homography_calibration')
        self.bridge = cv_bridge.CvBridge()
        self.latest = None
        self.latest_stamp = None
        self.got_log = False
        self.mtx, self.dist = load_calibration()
        self.sub = self.create_subscription(
            Image, '/camera/image_raw', self.on_image, 1)

    def on_image(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.latest = bgr
            self.latest_stamp = msg.header.stamp.sec + \
                msg.header.stamp.nanosec * 1e-9
            if not self.got_log:
                self.got_log = True
                print('[camera] 首帧已接收 %dx%d (fmt=%s)' % (
                    bgr.shape[1], bgr.shape[0], msg.encoding), flush=True)
        except Exception as e:
            print('[camera] 帧转换失败: %r' % e, flush=True)

    def evaluate(self, img):
        if img is None:
            return None, 'no_frame'
        result = make_homography(img, self.mtx, self.dist)
        if result is None:
            return None, '检测失败'
        h, cu, c, errs, why = result
        if h is None:
            return None, why or '检测失败'
        err_px, err_mm = errs
        if err_px > 6.0 or err_mm > 2.0:
            return None, '误差过大: %.2f px / %.2f mm (请放平棋盘格)' % (
                err_px, err_mm)
        return (h, cu, c, err_px, err_mm), None

    def save(self, img, res):
        h, cu, c, err_px, err_mm = res
        data = {
            'image_width': img.shape[1],
            'image_height': img.shape[0],
            'grid_spacing_mm': GRID_MM,
            'pattern_size': [9, 9],
            'homography_pixel_to_plane_mm':
                {'rows': 3, 'cols': 3,
                 'data': [float(v) for v in np.asarray(h).flatten()]},
            'reprojection_error_mm': err_mm,
            'reprojection_error_px': err_px,
            'frame': '板坐标系: 原点=角点网格一角, +X/+Y=棋盘两个正交主方向, '
                     '单位mm',
        }
        with open(OUT_YAML, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)
        vis = draw_annotation(img, c, h, 'RMS=%.3f mm (%.2f px)' % (
            err_mm, err_px))
        cv2.imwrite(OUT_PNG, vis)
        print('PASS  RMS=%.3f mm   (%.2f px)  ->  %s' % (
            err_mm, err_px, OUT_YAML))
        print('      可视化已保存: %s' % OUT_PNG)
        print('      H =')
        print(np.round(np.asarray(h), 6))

    def capture(self):
        if self.latest is None:
            print('[!] 还没收到图像，请确认相机节点在运行。')
            return
        img = self.latest.copy()
        res, why = self.evaluate(img)
        if res is None:
            print('FAIL  %s' % why)
            return
        self.save(img, res)


def main():
    rclpy.init()
    node = HomographyCalibration()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    autosave = True
    last_stamp = None
    t_start = time.monotonic()
    warned = False
    try:
        print('=====================================================')
        print('工作平面 Homography 采集节点')
        print('  请把棋盘格平放在工作台平面上 (要标定的高度/位置)')
        print('  状态: 自动检测；达标后自动保存 (回车=手动重存  a=关自动  q=退出)')
        print('=====================================================')
        while True:
            executor.spin_once(timeout_sec=0.05)
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            if ready:
                line = sys.stdin.readline()
                if not line:
                    break
                key = line.strip().lower()
                if key in ('q', 'quit', 'exit'):
                    break
                if key == 'a':
                    autosave = not autosave
                    print('[自动保存] %s' % ('开' if autosave else '关'),
                          flush=True)
                    continue
                node.capture()
            if node.latest is None:
                if not warned and time.monotonic() - t_start > 5:
                    warned = True
                    print('[i] 超过5秒未收到图像，请确认相机节点在运行。',
                          flush=True)
                continue
            if node.latest_stamp == last_stamp:
                continue
            last_stamp = node.latest_stamp
            print('[检测中] 正在分析当前帧 (棋盘格越大越慢，请保持静止)…',
                  flush=True)
            res, why = node.evaluate(node.latest)
            if res is None:
                print('待命中...  %s' % why, flush=True)
                continue
            if autosave:
                node.save(node.latest, res)
                autosave = False
                print('[自动保存已完成，按回车可重新保存；按 q 退出]',
                      flush=True)
            else:
                print('READY  RMS=%.3f mm (%.2f px)  按回车保存' % (
                    res[3], res[4]), flush=True)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
