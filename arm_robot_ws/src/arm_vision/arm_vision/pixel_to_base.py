#!/usr/bin/env python3
import os
import sys

from arm_vision.transform_utils import board_to_base
from arm_vision.transform_utils import load_board_transform
from arm_vision.transform_utils import load_homography
from arm_vision.transform_utils import pixel_to_board


def main():
    calib = os.path.expanduser('~/arm_robot_ws/calibration')
    h, grid_mm = load_homography(os.path.join(calib,
                                              'workspace_homography.yaml'))
    try:
        cfg = load_board_transform(os.path.join(
            calib, 'workspace_transform.yaml'))
    except FileNotFoundError:
        print('[!] 未找到 workspace_transform.yaml，请先运行 board_calibrate')
        return

    if len(sys.argv) < 3:
        print('用法: ros2 run arm_vision pixel_to_base <u> <v>')
        print('      u,v = 图像像素坐标 (x=列, y=行)')
        print('示例: ros2 run arm_vision pixel_to_base 1000 1000')
        return
    u = float(sys.argv[1])
    v = float(sys.argv[2])
    xm, ym = pixel_to_board(u, v, h)
    bx, by, bz = board_to_base(xm, ym, cfg)
    print('像素 (%.0f, %.0f)' % (u, v))
    print('  板坐标: X=%.2f mm  Y=%.2f mm' % (xm, ym))
    print('  base:  x=%.4f m  y=%.4f m  z=%.4f m' % (bx, by, bz))


if __name__ == '__main__':
    main()
