#!/usr/bin/env python3

import json
import math
import os
import sys
import threading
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
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, '/home/orangepi/arm_robot_ws/src/arm_vision')
YOLO_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'yolo')
sys.path.insert(0, YOLO_DIR)
os.environ['PYTHONPATH'] = '/home/orangepi/.local/lib/python3.10/site-packages:' + os.environ.get('PYTHONPATH', '')
from arm_vision.transform_utils import (board_to_base, load_board_transform,
                                        load_homography, pixel_to_board)

try:
    import cs_试管_yolo检测
    from cs_试管_yolo检测 import detect_centers, detect_grid
    YOLO_AVAILABLE = True
except Exception as e:
    detect_centers = None
    detect_grid = None
    YOLO_AVAILABLE = False
    print(f'YOLO import failed: {e}', flush=True)

CALIB_DIR = os.path.expanduser('~/arm_robot_ws/calibration')
Y_OFFSET_JSON = os.path.join(CALIB_DIR, 'gripper_y_offset.json')
YOLO_WEIGHTS = os.path.abspath(os.path.join(os.path.dirname(__file__), 'yolo', 'best.pt'))
# also check build dir
if not os.path.exists(YOLO_WEIGHTS):
    YOLO_WEIGHTS = '/home/orangepi/arm_robot_ws/src/arm_hardware/arm_hardware/yolo/best.pt'
KIT_JSON = os.path.abspath(os.path.join(os.path.dirname(__file__), 'yolo', 'kit_models.json'))
if not os.path.exists(KIT_JSON):
    KIT_JSON = '/home/orangepi/arm_robot_ws/src/arm_hardware/arm_hardware/yolo/kit_models.json'


@dataclass
class GraspConfig:
    hover_z_offset_m: float = 0.05
    drop_z_m: float = 0.0
    traj_time_s: float = 3.0
    y_offset_default_m: float = 0.02
    gripper_open: float = -1.0
    gripper_close: float = 1.0
    gripper_open_thresh: float = -0.5


def with_action_lock(func):
    def _wrapped(self, req, res):
        with self.action_lock:
            return func(self, req, res)
    return _wrapped


class VisionGraspNode(Node):
    def __init__(self):
        super().__init__('vision_grasp_node')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('hover_z_offset_m', 0.05)
        self.declare_parameter('drop_z_m', 0.0)
        self.declare_parameter('lift_z_m', 0.04)
        self.declare_parameter('place_drop_z_m', 0.0)
        self.declare_parameter('traj_time_s', 3.0)
        self.declare_parameter('min_area', 500)
        self.declare_parameter('use_hsv', False)
        self.declare_parameter('yolo_weights', YOLO_WEIGHTS)
        self.declare_parameter('yolo_conf', 0.20)
        self.declare_parameter('yolo_iou', 0.45)
        self.declare_parameter('use_yolo', True)
        self.declare_parameter('use_grid', True)
        self.declare_parameter('kit_json', KIT_JSON)
        self.declare_parameter('kit_id', 'cryo_9x9_9mm')
        self.declare_parameter('target_index', 0)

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
        self.use_grid = bool(self.get_parameter('use_grid').value)
        self.kit_json = str(self.get_parameter('kit_json').value)
        self.kit_id = str(self.get_parameter('kit_id').value)
        self.lift_z_m = float(self.get_parameter('lift_z_m').value)
        self.place_drop_z_m = float(self.get_parameter('place_drop_z_m').value)

        self.arm_traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip_traj_pub = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)

        self.js_sub = self.create_subscription(JointState, '/joint_states', self.js_cb, 10, callback_group=self.cb_group)
        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.img_cb, 10, callback_group=self.cb_group)
        self.latest_js = None
        self.latest_frame = None
        self.bridge = CvBridge()

        self.srv_align = self.create_service(Trigger, '~/align', self.align_cb, callback_group=self.cb_group)
        self.srv_grasp = self.create_service(Trigger, '~/grasp', self.grasp_cb, callback_group=self.cb_group)
        self.srv_grasp_next = self.create_service(Trigger, '~/grasp_next', self.grasp_next_cb, callback_group=self.cb_group)
        self.srv_next = self.create_service(Trigger, '~/next', self.next_cb, callback_group=self.cb_group)
        self.srv_release = self.create_service(Trigger, '~/release', self.release_cb, callback_group=self.cb_group)
        self.srv_reset = self.create_service(Trigger, '~/reset_targets', self.reset_cb, callback_group=self.cb_group)
        self.srv_home = self.create_service(Trigger, '~/home', self.home_cb, callback_group=self.cb_group)
        self.srv_detect = self.create_service(Trigger, '~/detect', self.detect_cb, callback_group=self.cb_group)
        self.srv_empty = self.create_service(Trigger, '~/empty', self.empty_cb, callback_group=self.cb_group)
        self.srv_place = self.create_service(Trigger, '~/place', self.place_cb, callback_group=self.cb_group)
        self.srv_pick_place = self.create_service(Trigger, '~/pick_place_next', self.pick_place_next_cb, callback_group=self.cb_group)

        self.action_lock = threading.Lock()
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
        self.targets = []
        self.target_done = []
        self.empty_targets = []
        self.empty_done = []
        self.held = False
        self.held_info = None
        self.held_source_slot = ''
        self.sel = 0
        self.grid_result = None

        self.get_logger().info(f'VisionGrasp ready (vision). y_table={len(self.y_offset_table)} yolo={YOLO_AVAILABLE} grid={self.use_grid} weights={self.yolo_weights}')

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

    def detect_grid_objects(self, frame):
        self.grid_result = None
        if frame is None or not self.use_yolo or not YOLO_AVAILABLE or detect_grid is None:
            return []
        if not os.path.exists(self.yolo_weights):
            self.get_logger().warn(f'yolo weights missing: {self.yolo_weights}')
            return []
        try:
            cv2.imwrite('/tmp/yolo_in.jpg', frame)
            result = detect_grid(frame, self.yolo_weights, kit_json_path=self.kit_json,
                                 imgsz=640, conf=self.yolo_conf, iou=self.yolo_iou,
                                 device='cpu', max_det=128, use_roi=False,
                                 kit_id=self.kit_id or None)
            self.grid_result = result
            pts = []
            for well in result.get('tubes', []):
                cx, cy = float(well['cx']), float(well['cy'])
                try:
                    bx, by = pixel_to_board(cx, cy, self.h)
                except Exception:
                    continue
                if -15.0 <= bx <= 80.0 and -25.0 <= by <= 80.0:
                    pts.append((cx, cy, well.get('slot_id', '')))
            return pts
        except Exception as e:
            self.get_logger().warn(f'YOLO grid detect failed: {e}')
            return []

    def detect_objects(self, frame):
        if frame is None:
            return []
        pts_out = []
        if self.use_yolo and YOLO_AVAILABLE and detect_centers is not None and os.path.exists(self.yolo_weights):
            try:
                tmp_path = '/tmp/yolo_in.jpg'
                cv2.imwrite(tmp_path, frame)
                res = detect_centers(tmp_path, self.yolo_weights, conf=self.yolo_conf,
                                     iou=self.yolo_iou, device='cpu', use_roi=False)
                pts = []
                if isinstance(res, list) and len(res) > 0:
                    if isinstance(res[0], dict) and 'cx' in res[0]:
                        pts = res
                    elif isinstance(res[0], dict) and 'points' in res[0]:
                        pts = res[0]['points']
                for p in pts:
                    cx, cy = float(p['cx']), float(p['cy'])
                    try:
                        bx, by = pixel_to_board(cx, cy, self.h)
                    except Exception:
                        continue
                    if -15.0 <= bx <= 80.0 and -25.0 <= by <= 80.0:
                        pts_out.append((cx, cy))
                if pts and not pts_out:
                    self.get_logger().warn(f'YOLO detections out of board range: {len(pts)}')
            except Exception as e:
                self.get_logger().warn(f'YOLO detect failed: {e}')
        if not pts_out and self.use_hsv:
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
            if best is not None:
                pts_out.append(best)
        return pts_out

    def pixel_to_base(self, u, v):
        try:
            bx, by = pixel_to_board(u, v, self.h)
        except Exception as e:
            self.get_logger().error(f'pixel_to_board failed: {e}')
            return None
        dy = self.interp_y_offset(bx, by)
        X, Y, Z = board_to_base(bx, by, self.board_cfg)
        X += -0.04
        Y += dy - 0.008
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

    def _build_target(self, u, v, slot_id):
        info = self.pixel_to_base(float(u), float(v))
        if info is None:
            return None
        info['u'] = float(u)
        info['v'] = float(v)
        info['slot_id'] = slot_id
        return info

    def _run_detect(self):
        if self.use_grid:
            dets = self.detect_grid_objects(self.latest_frame)
            pts = [(u, v) for u, v, _ in dets]
            slots = [sid for _, _, sid in dets]
        else:
            dets = self.detect_objects(self.latest_frame)
            pts = dets
            slots = [f'd{i + 1}' for i in range(len(dets))]
        targets = []
        for (u, v), sid in zip(pts, slots):
            info = self._build_target(u, v, sid)
            if info is not None:
                targets.append(info)
        self.targets = targets
        self.target_done = [False] * len(targets)

        self.empty_targets = []
        self.empty_done = []
        if self.use_grid and self.grid_result:
            for well in self.grid_result.get('empty_wells', []):
                try:
                    u, v = float(well['cx']), float(well['cy'])
                    bx, by = pixel_to_board(u, v, self.h)
                except Exception:
                    continue
                if not (-15.0 <= bx <= 80.0 and -25.0 <= by <= 80.0):
                    continue
                info = self._build_target(u, v, well.get('slot_id', ''))
                if info is not None:
                    self.empty_targets.append(info)
            self.empty_done = [False] * len(self.empty_targets)

        self.sel = 0
        self.set_parameters([Parameter('target_index', value=0)])
        self.last_target = targets[0] if targets else None
        return targets

    def _resolve_target(self):
        if not self.targets:
            self._run_detect()
        if not self.targets:
            return None, None
        idx = int(self.get_parameter('target_index').value)
        if idx < 0 or idx >= len(self.targets):
            idx = 0
        self.sel = idx
        return idx, self.targets[idx]

    def _set_selection(self, idx):
        self.sel = int(idx) % len(self.targets)
        self.set_parameters([Parameter('target_index', value=self.sel)])
        self.last_target = self.targets[self.sel]
        t = self.last_target
        return (f'selected {self.sel + 1}/{len(self.targets)} {t.get("slot_id", "")} '
                f'pixel({t["u"]:.1f},{t["v"]:.1f}) '
                f'board({t["bx"]:.1f},{t["by"]:.1f})mm '
                f'base_hover({t["base_hover"][0]:.4f},{t["base_hover"][1]:.4f},{t["base_hover"][2]:.4f})')

    def _grasp_target(self, info):
        qh, eh = self.ik_gripper_base(info['base_hover'])
        if qh is None:
            return False, 'hover IK failed'
        self.maybe_open_gripper()
        self.send_arm_traj(qh)
        time.sleep(self.cfg.traj_time_s + 0.5)
        if self.cfg.drop_z_m > 1e-6:
            qd, ed = self.ik_gripper_base(info['base_grip'])
            if qd is None:
                return False, 'descend IK failed'
            self.send_arm_traj(qd)
            time.sleep(self.cfg.traj_time_s + 0.5)
        lift_xyz = np.array(info['base_hover'], dtype=float)
        lift_xyz[2] += self.lift_z_m
        ql, el = self.ik_gripper_base(lift_xyz)
        if ql is None:
            return False, 'lift IK failed'
        self.send_grip_traj(self.cfg.gripper_close)
        time.sleep(1.5)
        self.send_arm_traj(ql)
        time.sleep(self.cfg.traj_time_s + 0.5)
        self.hover_joints = ql.copy()
        return True, 'ok'

    def _place_target(self, info):
        lift_xyz = np.array(info['base_hover'], dtype=float)
        lift_xyz[2] += self.lift_z_m
        ql, el = self.ik_gripper_base(lift_xyz)
        if ql is None:
            return False, 'place lift IK failed'
        self.send_arm_traj(ql)
        time.sleep(self.cfg.traj_time_s + 0.5)
        low_xyz = np.array(info['base_hover'], dtype=float)
        if self.place_drop_z_m > 1e-6:
            low_xyz[2] -= self.place_drop_z_m
        qd, ed = self.ik_gripper_base(low_xyz)
        if qd is None:
            return False, 'place IK failed'
        self.send_arm_traj(qd)
        time.sleep(self.cfg.traj_time_s + 0.5)
        self.send_grip_traj(self.cfg.gripper_open)
        time.sleep(1.5)
        self.send_arm_traj(ql)
        time.sleep(self.cfg.traj_time_s + 0.5)
        self.hover_joints = ql.copy()
        return True, 'ok'

    def _place_held(self):
        if not self.held:
            return False, 'no tube held', None, None
        candidates = [(i, t) for i, t in enumerate(self.empty_targets)
                      if not self.empty_done[i]
                      and t.get('slot_id') != self.held_source_slot]
        if not candidates:
            return False, 'no unused empty well', None, None
        source = (self.held_info['base_hover'][:2]
                  if self.held_info is not None else np.zeros(2))
        idx, info = min(
            candidates,
            key=lambda it: float(np.linalg.norm(
                np.array(it[1]['base_hover'][:2]) - source)))
        ok, why = self._place_target(info)
        if not ok:
            return False, why, idx, info
        self.empty_done[idx] = True
        left = sum(1 for d in self.empty_done if not d)
        slot = info.get('slot_id', '')
        source_slot = self.held_source_slot
        self.held = False
        self.held_info = None
        self.held_source_slot = ''
        return True, (f'placed {source_slot} -> {slot} '
                      f'empty({idx + 1}/{len(self.empty_targets)}) '
                      f'remaining_empty={left}'), idx, info

    @with_action_lock
    def detect_cb(self, req, res):
        targets = self._run_detect()
        head = ''
        g = self.grid_result
        if self.use_grid and g:
            fit = g.get('fit') or {}
            n_unassigned = sum(1 for w in g.get('grid_wells', []) if w.get('state') == 'unassigned')
            head = (f'kit={g.get("kit_id")} {g.get("rows")}x{g.get("cols")} '
                    f'fit={fit.get("matched_slots")}/{fit.get("total_slots")} '
                    f'tubes={len(g.get("tubes", []))} empty={len(g.get("empty_wells", []))} '
                    f'unassigned={n_unassigned} unassigned_tubes={len(g.get("unassigned_tubes", []))} '
                    f'usable_empty={len(self.empty_targets)}; ')
        if not targets and not head:
            res.success = False
            res.message = 'no object detected'
            return res
        parts = []
        for i, t in enumerate(targets):
            parts.append(f'[{i + 1}] {t.get("slot_id", "")} '
                         f'board({t["bx"]:.1f},{t["by"]:.1f})mm '
                         f'base({t["base_hover"][0]:.4f},{t["base_hover"][1]:.4f},{t["base_hover"][2]:.4f}) dy={t["dy"]:.3f}')
        res.success = True
        res.message = head + f'{len(targets)} grasp targets: ' + (' | '.join(parts) if parts else 'none')
        self.get_logger().info(res.message)
        return res

    @with_action_lock
    def empty_cb(self, req, res):
        if not self.targets and not self.empty_targets:
            self._run_detect()
        if not self.empty_targets:
            res.success = False
            res.message = 'no empty well detected'
            return res
        parts = []
        for i, t in enumerate(self.empty_targets):
            state = 'used' if self.empty_done[i] else 'free'
            parts.append(f'[{i + 1}] {t.get("slot_id", "")} '
                         f'board({t["bx"]:.1f},{t["by"]:.1f}) '
                         f'base({t["base_hover"][0]:.4f},{t["base_hover"][1]:.4f}) {state}')
        free = sum(1 for d in self.empty_done if not d)
        shown = parts[:12]
        if len(parts) > len(shown):
            shown.append(f'... +{len(parts) - len(shown)} more')
        res.success = True
        res.message = f'{free}/{len(self.empty_targets)} empty wells: ' + ' | '.join(shown)
        self.get_logger().info(res.message)
        return res

    @with_action_lock
    def next_cb(self, req, res):
        if not self.targets:
            self._run_detect()
        if not self.targets:
            res.success = False
            res.message = 'no object detected'
            return res
        msg = self._set_selection(self.sel + 1)
        res.success = True
        res.message = msg
        self.get_logger().info(msg)
        return res

    @with_action_lock
    def reset_cb(self, req, res):
        self.targets = []
        self.target_done = []
        self.empty_targets = []
        self.empty_done = []
        self.held = False
        self.held_info = None
        self.held_source_slot = ''
        self.sel = 0
        self.last_target = None
        self.grid_result = None
        self.set_parameters([Parameter('target_index', value=0)])
        res.success = True
        res.message = 'targets and empty wells reset'
        return res

    @with_action_lock
    def align_cb(self, req, res):
        idx, info = self._resolve_target()
        if info is None:
            res.success = False
            res.message = 'no object detected'
            return res
        q, e = self.ik_gripper_base(info['base_hover'])
        if q is None:
            res.success = False
            res.message = 'IK failed'
            return res
        self.hover_joints = q.copy()
        qd = np.degrees(q)
        self.send_arm_traj(q)
        res.success = True
        res.message = (f'aligned [{idx + 1}/{len(self.targets)}] {info.get("slot_id", "")} '
                       f'board({info["bx"]:.1f},{info["by"]:.1f}) '
                       f'dy={info["dy"]:.3f} IKerr={e * 1000:.1f}mm '
                       f'deg={[round(float(x), 1) for x in qd]}')
        self.get_logger().info(res.message)
        return res

    @with_action_lock
    def grasp_cb(self, req, res):
        if self.held:
            res.success = False
            res.message = 'tube already held; call /place before grasping again'
            return res
        idx, info = self._resolve_target()
        if info is None:
            res.success = False
            res.message = 'no object detected'
            return res
        ok, why = self._grasp_target(info)
        if not ok:
            res.success = False
            res.message = why
            return res
        if idx < len(self.target_done):
            self.target_done[idx] = True
        self.held = True
        self.held_info = info
        self.held_source_slot = info.get('slot_id', '')
        res.success = True
        res.message = (f'grasp done [{idx + 1}/{len(self.targets)}] {info.get("slot_id", "")} '
                       f'board({info["bx"]:.1f},{info["by"]:.1f}) dy={info["dy"]:.3f} '
                       f'(call /place to drop)')
        self.get_logger().info(res.message)
        return res

    @with_action_lock
    def grasp_next_cb(self, req, res):
        if self.held:
            res.success = False
            res.message = 'tube already held; call /place before grasping again'
            return res
        if not self.targets:
            self._run_detect()
        if not self.targets:
            res.success = False
            res.message = 'no object detected'
            return res
        remaining = [i for i, d in enumerate(self.target_done) if not d]
        if not remaining:
            res.success = False
            res.message = f'all {len(self.targets)} targets done; call /reset_targets + /detect'
            return res
        idx = remaining[0]
        self._set_selection(idx)
        info = self.targets[idx]
        ok, why = self._grasp_target(info)
        if not ok:
            res.success = False
            res.message = why
            return res
        self.target_done[idx] = True
        self.held = True
        self.held_info = info
        self.held_source_slot = info.get('slot_id', '')
        left = len(self.targets) - sum(self.target_done)
        res.success = True
        res.message = (f'grasp_next done [{idx + 1}/{len(self.targets)}] {info.get("slot_id", "")} '
                       f'board({info["bx"]:.1f},{info["by"]:.1f}) remaining={left} '
                       f'(gripper closed; call /place to drop)')
        self.get_logger().info(res.message)
        if left > 0:
            self._set_selection(remaining[1] if len(remaining) > 1 else idx)
        return res

    @with_action_lock
    def release_cb(self, req, res):
        self.send_grip_traj(self.cfg.gripper_open)
        time.sleep(1.5)
        self.held = False
        self.held_info = None
        self.held_source_slot = ''
        res.success = True
        res.message = f'gripper released (cmd={self.cfg.gripper_open})'
        self.get_logger().info(res.message)
        return res

    @with_action_lock
    def place_cb(self, req, res):
        ok, msg, idx, info = self._place_held()
        if not ok:
            res.success = False
            res.message = msg
            return res
        res.success = True
        res.message = f'place done {msg}'
        self.get_logger().info(res.message)
        return res

    @with_action_lock
    def pick_place_next_cb(self, req, res):
        if not self.targets:
            self._run_detect()
        had_held = self.held
        if had_held:
            ok, msg, _, _ = self._place_held()
            if not ok:
                res.success = False
                res.message = f'place held tube failed: {msg}'
                return res
        remaining = [i for i, d in enumerate(self.target_done) if not d]
        if not remaining:
            res.success = False
            res.message = (f'all {len(self.targets)} tubes done'
                           + ('; held tube placed' if had_held else ''))
            return res
        idx = remaining[0]
        info = self.targets[idx]
        ok, why = self._grasp_target(info)
        if not ok:
            res.success = False
            res.message = why
            return res
        self.target_done[idx] = True
        self.held = True
        self.held_info = info
        self.held_source_slot = info.get('slot_id', '')
        ok, msg, _, _ = self._place_held()
        if not ok:
            res.success = False
            res.message = (f'picked {self.held_source_slot} but place failed: {msg}; '
                           f'tube still held')
            self.get_logger().warn(res.message)
            return res
        left = len(self.targets) - sum(self.target_done)
        left_empty = sum(1 for d in self.empty_done if not d)
        res.success = True
        res.message = (f'pick_place_next done source={info.get("slot_id", "")} '
                       f'board({info["bx"]:.1f},{info["by"]:.1f}) '
                       f'{msg} remaining_tubes={left}')
        res.message += f' remaining_empty={left_empty}'
        self.get_logger().info(res.message)
        return res

    @with_action_lock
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
