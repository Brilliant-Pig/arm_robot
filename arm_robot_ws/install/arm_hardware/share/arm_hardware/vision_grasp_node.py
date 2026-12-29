#!/usr/bin/env python3

import json
import math
import os
import sys
import time
from dataclasses import dataclass
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from moveit_msgs.srv import GetPositionFK
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, '/home/orangepi/arm_robot_ws/src/arm_vision')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'yolo'))
os.environ.setdefault('PYTHONPATH', '/home/orangepi/.local/lib/python3.10/site-packages:' + os.environ.get('PYTHONPATH', ''))
from arm_vision.transform_utils import (board_to_base, load_board_transform,
                                        load_homography, pixel_to_board)

try:
    from cs_试管_yolo检测 import detect_centers
    YOLO_AVAILABLE = True
except Exception as e:
    detect_centers = None
    YOLO_AVAILABLE = False
    print(f'YOLO import failed: {e}', flush=True)

CALIB_DIR = os.path.expanduser('~/arm_robot_ws/calibration')
Y_OFFSET_JSON = os.path.join(CALIB_DIR, 'gripper_y_offset.json')
YOLO_WEIGHTS = os.path.abspath(os.path.join(os.path.dirname(__file__), 'yolo', 'yolo11n.pt'))
# also check build dir
if not os.path.exists(YOLO_WEIGHTS):
    YOLO_WEIGHTS = '/home/orangepi/arm_robot_ws/src/arm_hardware/arm_hardware/yolo/yolo11n.pt'


@dataclass
class GraspConfig:
    hover_z_offset_m: float = 0.05
    drop_z_m: float = 0.03
    traj_time_s: float = 3.0
    y_offset_default_m: float = 0.02
    gripper_open: float = -1.0
    gripper_close: float = 1.0
    gripper_open_thresh: float = -0.5


class VisionGraspNode(Node):
    def __init__(self):
        super().__init__('vision_grasp_node')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('hover_z_offset_m', 0.05)
        self.declare_parameter('drop_z_m', 0.03)
        self.declare_parameter('traj_time_s', 3.0)
        self.declare_parameter('min_area', 500)
        self.declare_parameter('use_hsv', False)
        self.declare_parameter('yolo_weights', YOLO_WEIGHTS)
        self.declare_parameter('yolo_conf', 0.25)
        self.declare_parameter('yolo_iou', 0.45)
        self.declare_parameter('use_yolo', True)

        self.cfg = GraspConfig(
            hover_z_offset_m=float(self.get_parameter('hover_z_offset_m').value),
            drop_z_m=float(self.get_parameter('drop_z_m').value),
            traj_time_s=float(self.get_parameter('traj_time_s').value),
        )
        self.min_area = int(self.get_parameter('min_area').value)
        self.use_hsv = bool(self.get_parameter('use_hsv').value)
        self.yolo_weights = str(self.get_parameter('yolo_weights').value)
        self.yolo_conf = float(self.get_parameter('yolo_conf').value)
        self.yolo_iou = float(self.get_parameter('yolo_iou').value)
        self.use_yolo = bool(self.get_parameter('use_yolo').value)

        self.arm_traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip_traj_pub = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)

        self.js_sub = self.create_subscription(JointState, '/joint_states', self.js_cb, 10, callback_group=self.cb_group)
        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.img_cb, 10, callback_group=self.cb_group)
        self.latest_js = None
        self.latest_frame = None
        self.bridge = CvBridge()

        self.srv_align = self.create_service(Trigger, '~/align', self.align_cb, callback_group=self.cb_group)
        self.srv_grasp = self.create_service(Trigger, '~/grasp', self.grasp_cb, callback_group=self.cb_group)
        self.srv_home = self.create_service(Trigger, '~/home', self.home_cb, callback_group=self.cb_group)
        self.srv_detect = self.create_service(Trigger, '~/detect', self.detect_cb, callback_group=self.cb_group)

        self.fk_cli = self.create_client(GetPositionFK, '/compute_fk', callback_group=self.cb_group)

        try:
            self.h, self.grid = load_homography()
        except Exception as e:
            self.get_logger().warn(f'homography load failed: {e}')
            self.h = np.eye(3)
        try:
            self.board_cfg = load_board_transform()
        except Exception as e:
            self.get_logger().warn(f'board transform load failed: {e}')
            self.board_cfg = {}

        self.y_offset_table = self.load_y_offset_table()

        self.arm_joints = ['joint0', 'joint1', 'joint2', 'joint3', 'joint4']
        self.LO = np.array([-1.5, -1.5, -1.5, -1.5, -1.5])
        self.HI = np.array([1.5, 1.5, 1.5, 1.5, 1.5])
        self.hover_joints = None
        self.last_target = None

        self.get_logger().info(f'VisionGrasp ready (vision). y_table={len(self.y_offset_table)} yolo={YOLO_AVAILABLE} weights={self.yolo_weights}')

    def load_y_offset_table(self) -> List[Tuple[float, float, float]]:
        if os.path.exists(Y_OFFSET_JSON):
            try:
                with open(Y_OFFSET_JSON) as f:
                    data = json.load(f)
                out = []
                for it in data:
                    out.append((float(it['bx']), float(it['by']), float(it['dy_m'])))
                return out
            except Exception as e:
                self.get_logger().warn(f'load y_offset table failed: {e}')
        return [(30.0, 30.0, 0.01), (40.0, 40.0, 0.02), (50.0, 50.0, 0.03), (30.0, 60.0, 0.02)]

    def interp_y_offset(self, bx: float, by: float) -> float:
        if not self.y_offset_table:
            return self.cfg.y_offset_default_m
        # try bilinear in grid if possible
        xs = sorted(set([p[0] for p in self.y_offset_table]))
        ys = sorted(set([p[1] for p in self.y_offset_table]))
        if len(xs) >= 2 and len(ys) >= 2:
            # find grid cell
            for i in range(len(xs) - 1):
                if xs[i] <= bx <= xs[i + 1]:
                    x0, x1 = xs[i], xs[i + 1]
                    break
            else:
                x0 = xs[0] if bx <= xs[0] else xs[-1]
                x1 = x0
            for j in range(len(ys) - 1):
                if ys[j] <= by <= ys[j + 1]:
                    y0, y1 = ys[j], ys[j + 1]
                    break
            else:
                y0 = ys[0] if by <= ys[0] else ys[-1]
                y1 = y0
            # get values
            def getv(x, y):
                for tx, ty, tdy in self.y_offset_table:
                    if abs(tx - x) < 1e-6 and abs(ty - y) < 1e-6:
                        return tdy
                return None
            v00 = getv(x0, y0)
            v10 = getv(x1, y0)
            v01 = getv(x0, y1)
            v11 = getv(x1, y1)
            if None not in (v00, v10, v01, v11) and x1 != x0 and y1 != y0:
                tx = (bx - x0) / (x1 - x0)
                ty = (by - y0) / (y1 - y0)
                v = (v00 * (1 - tx) * (1 - ty) +
                     v10 * tx * (1 - ty) +
                     v01 * (1 - tx) * ty +
                     v11 * tx * ty)
                return float(v)
        # fallback nearest
        best = None
        bestd = 1e18
        for tbx, tby, tdy in self.y_offset_table:
            d = (tbx - bx) ** 2 + (tby - by) ** 2
            if d < bestd:
                bestd = d
                best = tdy
        if best is not None and bestd < (25.0) ** 2:
            return best
        return self.cfg.y_offset_default_m

    def js_cb(self, msg: JointState):
        self.latest_js = msg

    def img_cb(self, msg: Image):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().debug(f'cv_bridge err: {e}')

    def get_seed(self):
        if self.latest_js is None:
            return None
        cm = dict(zip(self.latest_js.name, self.latest_js.position))
        return np.array([float(cm.get(j, 0.0)) for j in self.arm_joints])

    def fk_gripper_base(self, q):
        if not self.fk_cli.service_is_ready():
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = 'base_link'
        req.fk_link_names = ['gripper_base']
        req.robot_state.is_diff = False
        req.robot_state.joint_state.name = self.arm_joints
        req.robot_state.joint_state.position = [float(v) for v in q]
        fut = self.fk_cli.call_async(req)
        start = time.time()
        while not fut.done() and time.time() - start < 1.5:
            time.sleep(0.01)
        if not fut.done():
            return None
        res = fut.result()
        if res is None or res.error_code.val != 1:
            return None
        p = res.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def ik_gripper_base(self, target_xyz: np.ndarray):
        seed = self.get_seed()
        if seed is None:
            return None, None
        q = np.clip(seed.copy(), self.LO, self.HI)

        def fk(qv):
            p = self.fk_gripper_base(qv)
            return p

        for it in range(80):
            p = fk(q)
            if p is None:
                break
            err = target_xyz - p
            if np.linalg.norm(err) < 0.002:
                break
            J = np.zeros((3, 5))
            dq = 1e-3
            for j in range(5):
                qp = q.copy()
                qp[j] += dq
                fp = fk(qp)
                if fp is None:
                    J[:, j] = 0
                else:
                    J[:, j] = (fp - p) / dq
            A = J @ J.T + (0.05 ** 2) * np.eye(3)
            try:
                dqv = J.T @ np.linalg.solve(A, err)
            except Exception:
                break
            nd = np.linalg.norm(dqv)
            if nd > 0.2:
                dqv *= 0.2 / nd
            q = np.clip(q + 0.6 * dqv, self.LO, self.HI)
        p = fk(q)
        if p is None:
            return None, None
        e = np.linalg.norm(target_xyz - p)
        return q, e

    def detect_object(self, frame):
        if frame is None:
            return None
        if self.use_yolo and YOLO_AVAILABLE and detect_centers is not None and os.path.exists(self.yolo_weights):
            try:
                tmp_path = '/tmp/yolo_in.jpg'
                cv2.imwrite(tmp_path, frame)
                res = detect_centers(tmp_path, self.yolo_weights, conf=self.yolo_conf,
                                     iou=self.yolo_iou, device='cpu', use_roi=False)
                if isinstance(res, list) and len(res) > 0:
                    # detect_centers single file returns list of points
                    if isinstance(res[0], dict) and 'cx' in res[0]:
                        p = res[0]
                        return (float(p['cx']), float(p['cy']))
                    # sometimes might be different
                elif isinstance(res, list) and len(res) > 0 and isinstance(res[0], dict) and 'points' in res[0]:
                    pts = res[0]['points']
                    if pts:
                        p = pts[0]
                        return (float(p['cx']), float(p['cy']))
            except Exception as e:
                self.get_logger().warn(f'YOLO detect failed: {e}')
        if self.use_hsv:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            lower = np.array([0, 30, 30])
            upper = np.array([179, 255, 255])
            mask = cv2.inRange(hsv, lower, upper)
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            best = None
            best_area = 0
            for c in contours:
                area = cv2.contourArea(c)
                if area < self.min_area:
                    continue
                if area > best_area:
                    M = cv2.moments(c)
                    if M['m00'] == 0:
                        continue
                    cx = M['m10'] / M['m00']
                    cy = M['m01'] / M['m00']
                    best_area = area
                    best = (cx, cy)
            return best
        return None

    def pixel_to_base(self, u, v):
        try:
            bx, by = pixel_to_board(u, v, self.h)
        except Exception as e:
            self.get_logger().error(f'pixel_to_board failed: {e}')
            return None
        dy = self.interp_y_offset(bx, by)
        X, Y, Z = board_to_base(bx, by, self.board_cfg)
        X += 0.0
        Y += dy
        Z_hover = Z + self.cfg.hover_z_offset_m
        return {'bx': bx, 'by': by, 'dy': dy, 'base_hover': np.array([X, Y, Z_hover]),
                'base_grip': np.array([X, Y, Z_hover - self.cfg.drop_z_m])}

    def send_arm_traj(self, q_rad):
        traj = JointTrajectory()
        traj.joint_names = list(self.arm_joints)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q_rad]
        pt.time_from_start.sec = int(self.cfg.traj_time_s)
        pt.time_from_start.nanosec = int(round((self.cfg.traj_time_s - int(self.cfg.traj_time_s)) * 1e9))
        traj.points.append(pt)
        self.arm_traj_pub.publish(traj)

    def send_grip_traj(self, val):
        traj = JointTrajectory()
        traj.joint_names = ['gripper_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [float(val)]
        pt.time_from_start.sec = 1
        pt.time_from_start.nanosec = 0
        traj.points.append(pt)
        self.grip_traj_pub.publish(traj)

    def get_gripper_pos(self):
        if self.latest_js is None:
            return None
        try:
            i = self.latest_js.name.index('gripper_joint')
            return self.latest_js.position[i]
        except Exception:
            return None

    def maybe_open_gripper(self):
        gp = self.get_gripper_pos()
        if gp is None:
            return
        if gp < self.cfg.gripper_open_thresh:
            self.send_grip_traj(self.cfg.gripper_open)
            time.sleep(1.5)

    def detect_cb(self, req, res):
        det = self.detect_object(self.latest_frame)
        if det is None:
            res.success = False
            res.message = 'no object detected'
            return res
        u, v = det
        info = self.pixel_to_base(u, v)
        if info is None:
            res.success = False
            res.message = 'pixel->base failed'
            return res
        self.last_target = info
        res.success = True
        res.message = f'pixel({u:.1f},{v:.1f}) board({info["bx"]:.1f},{info["by"]:.1f})mm base_hover({info["base_hover"][0]:.4f},{info["base_hover"][1]:.4f},{info["base_hover"][2]:.4f}) dy={info["dy"]:.3f}'
        self.get_logger().info(res.message)
        return res

    def align_cb(self, req, res):
        if self.last_target is None:
            det = self.detect_object(self.latest_frame)
            if det is None:
                res.success = False
                res.message = 'no object detected'
                return res
            u, v = det
            info = self.pixel_to_base(u, v)
            if info is None:
                res.success = False
                res.message = 'pixel->base failed'
                return res
            self.last_target = info
        info = self.last_target
        q, e = self.ik_gripper_base(info['base_hover'])
        if q is None:
            res.success = False
            res.message = 'IK failed'
            return res
        self.hover_joints = q.copy()
        qd = np.degrees(q)
        self.send_arm_traj(q)
        res.success = True
        res.message = f'aligned pixel->board({info["bx"]:.1f},{info["by"]:.1f}) dy={info["dy"]:.3f} IKerr={e*1000:.1f}mm deg={[round(float(x),1) for x in qd]}'
        self.get_logger().info(res.message)
        return res

    def grasp_cb(self, req, res):
        if self.last_target is None:
            det = self.detect_object(self.latest_frame)
            if det is None:
                res.success = False
                res.message = 'no object detected'
                return res
            u, v = det
            info = self.pixel_to_base(u, v)
            if info is None:
                res.success = False
                res.message = 'pixel->base failed'
                return res
            self.last_target = info
        info = self.last_target
        qh, eh = self.ik_gripper_base(info['base_hover'])
        if qh is None:
            res.success = False
            res.message = 'hover IK failed'
            return res
        self.maybe_open_gripper()
        self.send_arm_traj(qh)
        time.sleep(self.cfg.traj_time_s + 0.5)
        qd, ed = self.ik_gripper_base(info['base_grip'])
        if qd is None:
            res.success = False
            res.message = 'descend IK failed'
            return res
        self.send_arm_traj(qd)
        time.sleep(self.cfg.traj_time_s + 0.5)
        self.send_grip_traj(self.cfg.gripper_close)
        time.sleep(1.5)
        self.send_arm_traj(qh)
        time.sleep(self.cfg.traj_time_s + 0.5)
        res.success = True
        res.message = f'grasp done pixel->board({info["bx"]:.1f},{info["by"]:.1f}) dy={info["dy"]:.3f}'
        self.get_logger().info(res.message)
        return res

    def home_cb(self, req, res):
        if self.hover_joints is None:
            res.success = False
            res.message = 'no hover saved'
            return res
        self.send_arm_traj(self.hover_joints)
        res.success = True
        res.message = 'sent home/hover'
        return res


def main(args=None):
    rclpy.init(args=args)
    node = VisionGraspNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
