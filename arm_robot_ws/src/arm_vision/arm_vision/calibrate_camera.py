#!/usr/bin/env python3
import cv2
import glob
import os

from arm_vision.capture_checkerboard import (detect_corners, analyze_image,
                                             sharpness_score)

import numpy as np
import yaml

MIN_SHARPNESS_CALIB = 220.0


def load_images(images_dir):
    patterns = [os.path.join(images_dir, '*.png'),
                os.path.join(images_dir, '*.jpg'),
                os.path.join(images_dir, '*.jpeg')]
    paths = []
    for p in patterns:
        paths.extend(glob.glob(p))
    paths.sort()
    return paths


def calibrate(images_dir, square_size=0.01):
    paths = load_images(images_dir)
    if not paths:
        print('没有找到任何图片: %s' % images_dir)
        return None

    pattern_size = (9, 9)
    objp = np.zeros((np.prod(pattern_size), 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern_size[0],
                           0:pattern_size[1]].T.reshape(-1, 2)
    objp *= square_size

    obj_points = []
    img_points = []
    good_paths = []
    bad = []

    for p in paths:
        img = cv2.imread(p, cv2.IMREAD_COLOR)
        if img is None:
            print('无法读取: %s' % p)
            continue
        ok, reasons = analyze_image(img)
        if not ok:
            bad.append((p, reasons))
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if sharpness_score(gray) < MIN_SHARPNESS_CALIB:
            bad.append((p, ['画面偏糊 (Laplacian=%.0f < %d)'
                            % (sharpness_score(gray), MIN_SHARPNESS_CALIB)]))
            continue
        found, corners, _ = detect_corners(img)
        if not found:
            bad.append((p, ['角点检测失败']))
            continue
        obj_points.append(objp)
        img_points.append(corners)
        good_paths.append(p)

    print('待标定图片: %d 张' % len(good_paths))
    for p, reasons in bad:
        print('  剔除(不合格): %s  %s' % (
            os.path.basename(p), '; '.join(reasons)))

    if len(good_paths) < 5:
        print('合格图片不足5张，无法标定。请补充棋盘格图片。')
        return None

    gray0 = cv2.cvtColor(cv2.imread(good_paths[0], cv2.IMREAD_COLOR),
                         cv2.COLOR_BGR2GRAY)
    h, w = gray0.shape[:2]

    rms, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, (w, h), None, None)

    print('==========================================')
    print('标定完成:')
    print('  图像尺寸: %d x %d' % (w, h))
    print('  图片数: %d' % len(good_paths))
    print('  RMS 重投影误差: %.5f px' % rms)
    print('  相机矩阵 K:')
    print(mtx)
    print('  畸变系数 D:')
    print(dist.ravel())
    print('--------------------------------------------------')
    print('各图重投影误差:')
    max_err = 0.0
    worst = ''
    for i, (p, obj, img) in enumerate(zip(good_paths, obj_points, img_points)):
        imgpts, _ = cv2.projectPoints(obj, rvecs[i], tvecs[i], mtx, dist)
        err = np.mean(np.linalg.norm(imgpts.reshape(-1, 2)
                                     - img.reshape(-1, 2), axis=1))
        marker = '  <-- 偏高' if err > max(1.0, 2.0 * rms) else ''
        print('  %s  %.4f px%s' % (os.path.basename(p), err, marker))
        if err > max_err:
            max_err = err
            worst = p
    print('--------------------------------------------------')
    print('最大单图误差: %.4f px @ %s' % (max_err, os.path.basename(worst)))

    return {'good': good_paths, 'bad': bad, 'rms': rms, 'mtx': mtx,
            'dist': dist, 'w': w, 'h': h}


def save_yaml(result, out_path):
    mtx = result['mtx']
    dist = result['dist']
    data = {
        'image_width': result['w'],
        'image_height': result['h'],
        'camera_matrix':
            {'rows': 3, 'cols': 3,
             'data': [float(v) for v in mtx.flatten()]},
        'distortion_coefficients':
            {'rows': 1, 'cols': len(dist.ravel()),
             'data': [float(v) for v in dist.ravel()]},
        'distortion_model': 'plumb_bob',
        'reprojection_error': float(result['rms']),
        'calibration_images': [os.path.basename(p)
                               for p in result['good']],
    }
    with open(out_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print('已保存: %s' % out_path)


def make_undistorted(result, images_dir, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    for i, p in enumerate(result['good']):
        img = cv2.imread(p, cv2.IMREAD_COLOR)
        h, w = img.shape[:2]
        new = cv2.undistort(img, result['mtx'], result['dist'])
        out = os.path.join(out_dir, 'undistorted_%03d%s' % (
            i, os.path.splitext(os.path.basename(p))[1]))
        cv2.imwrite(out, new)
    print('去畸变验证图已生成: %s' % out_dir)


def main():
    base = os.path.expanduser('~/arm_robot_ws/calibration')
    images_dir = os.path.join(base, 'images')
    out_yaml = os.path.join(base, 'camera_calibration.yaml')
    out_dir = os.path.join(base, 'undistorted')

    result = calibrate(images_dir)
    if result is None:
        return 1
    save_yaml(result, out_yaml)
    make_undistorted(result, images_dir, out_dir)
    return 0


if __name__ == '__main__':
    main()
