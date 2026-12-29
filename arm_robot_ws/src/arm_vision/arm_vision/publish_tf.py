#!/usr/bin/env python3
import math
import os

import numpy as np

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from arm_vision.transform_utils import t_matrix_from_board_cfg

BASE_DIR = os.path.expanduser('~/arm_robot_ws/calibration')


def rot2q(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return (float((m[2][1] - m[1][2]) / s),
                float((m[0][2] - m[2][0]) / s),
                float((m[1][0] - m[0][1]) / s),
                float(0.25 * s))
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (float(0.25 * s), float((m[0][1] + m[1][0]) / s),
                float((m[0][2] + m[2][0]) / s), float((m[2][1] - m[1][2]) / s))
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return (float((m[0][1] + m[1][0]) / s), float(0.25 * s),
                float((m[1][2] + m[2][1]) / s), float((m[0][2] - m[2][0]) / s))
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return (float((m[0][2] + m[2][0]) / s), float((m[1][2] + m[2][1]) / s),
            float(0.25 * s), float((m[1][0] - m[0][1]) / s))


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rz_rad(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def tf_msg(child, parent, t, q):
    m = TransformStamped()
    m.header.frame_id = parent
    m.child_frame_id = child
    m.transform.translation.x = t[0]
    m.transform.translation.y = t[1]
    m.transform.translation.z = t[2]
    (m.transform.rotation.x, m.transform.rotation.y,
     m.transform.rotation.z, m.transform.rotation.w) = q
    return m


def mat4_rt(r, t):
    m = np.eye(4)
    m[0:3, 0:3] = r
    m[0:3, 3] = t
    return m


def compose(ta, ra, tb, rb):
    return mat4_rt(ra, ta) @ mat4_rt(rb, tb)


def main():
    rclpy.init()
    node = Node('publish_camera_tf')
    pub = StaticTransformBroadcaster(node)

    box = []
    box.append(tf_msg('base_link', 'world', (0.0, 0.0, 0.0),
                      (0.0, 0.0, 0.0, 1.0)))

    # base→camera_optical: 光学系 x=右(+X) y=下(-Y) z=前(向下,-Z)
    r_base_opt = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]])
    t_cam_base = np.array([0.0, 0.305, 0.470])
    # camera_link→optical 标准默认旋 Rz(-90)Rx(-90)
    r_cl_opt = rz_rad(-math.pi / 2) @ rx(-math.pi / 2)
    base_to_opt = mat4_rt(r_base_opt, t_cam_base)
    cl_to_opt = mat4_rt(r_cl_opt, np.zeros(3))
    base_to_cl = base_to_opt @ np.linalg.inv(cl_to_opt)
    box.append(tf_msg('camera_link', 'base_link',
                      base_to_cl[0:3, 3],
                      rot2q(base_to_cl[0:3, 0:3])))
    box.append(tf_msg('camera_optical_frame', 'camera_link',
                      (0.0, 0.0, 0.0), rot2q(r_cl_opt)))

    yaml_path = os.path.join(BASE_DIR, 'workspace_transform.yaml')
    if os.path.exists(yaml_path):
        import yaml as _yaml
        with open(yaml_path) as f:
            cfg = _yaml.safe_load(f)
        t = t_matrix_from_board_cfg(cfg)
        box.append(tf_msg('board_frame', 'base_link',
                          t[0:3, 3], rot2q(t[0:3, 0:3])))
        node.get_logger().info('board_frame 已发布 (板坐标系)')
    else:
        node.get_logger().info(
            '未找到 %s，跳过 board_frame；先运行 board_calibrate' % yaml_path)

    pub.sendTransform(box)
    node.get_logger().info('已发布静态TF: world→base_link, '
                           'base_link→camera_link→camera_optical_frame')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
