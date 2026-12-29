#!/usr/bin/env python3
import math
import os

import numpy as np
import yaml

CALIB_DIR = os.path.expanduser('~/arm_robot_ws/calibration')
HOMO_YAML = os.path.join(CALIB_DIR, 'workspace_homography.yaml')
BOARD_YAML = os.path.join(CALIB_DIR, 'workspace_transform.yaml')


def load_homography(path=HOMO_YAML):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    h = np.array(cfg['homography_pixel_to_plane_mm']['data']).reshape(3, 3)
    return h, cfg.get('grid_spacing_mm', 10.0)


def load_board_transform(path=BOARD_YAML):
    with open(path) as f:
        return yaml.safe_load(f)


def pixel_to_board(u, v, h):
    # 存储的 H 是 板mm→像素(findHomography(obj→pts))，换算需取逆
    p = np.linalg.inv(h) @ np.array([float(u), float(v), 1.0])
    return p[0] / p[2], p[1] / p[2]


def rz(theta_rad):
    c, s = math.cos(theta_rad), math.sin(theta_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def board_to_base(x_mm, y_mm, cfg):
    theta = math.radians(cfg.get('theta_deg', 0.0))
    t0 = np.array([cfg['dx_m'], cfg['dy_m'], cfg['z_plane_m']])
    r = rz(theta)
    p = r @ np.array([x_mm / 1000.0, y_mm / 1000.0, 0.0]) + t0
    return p[0], p[1], p[2]


def t_matrix_from_board_cfg(cfg):
    t0 = np.array([cfg['dx_m'], cfg['dy_m'], cfg['z_plane_m']])
    return _t_matrix(t0, math.radians(cfg.get('theta_deg', 0.0)))


def _t_matrix(t0, theta_rad):
    t = np.eye(4)
    t[0:3, 3] = t0
    t[0:3, 0:3] = rz(theta_rad)
    return t
