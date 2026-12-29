#!/usr/bin/env python3
import math
import sys

import rclpy
import yaml
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from arm_vision.transform_utils import BOARD_YAML

OUT_YAML = BOARD_YAML


def save_inyaml(path, data):
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)


def parse_float(prompt, default=None):
    while True:
        s = input(prompt).strip()
        if not s and default is not None:
            return float(default)
        try:
            return float(s)
        except ValueError:
            print('[i] 请输入数值，例如 0.0125')


# ---------------- 手动量测模式 ----------------
def manual_mode():
    print('=====================================================')
    print('阶段4 板→机械臂底座 平移量标定 (手动量测)')
    print('  请确认: 棋盘格仍平放在【Homography实拍时】的位置和角度。')
    print('  需要: 米尺，量 3 个数。单位全部用 米(m)。')
    print('  约定: base +X=右 +Y=正前方(朝相机) +Z=上')
    print('=====================================================')
    print()
    print('1) z_plane_m : 工作台板面到机械臂底座底面的垂直高度')
    z = parse_float('   输入 z_plane_m (例如 0.25)：')
    print()
    print('2) dx_m : 板原点角(plane_mapping.png 黄色圆点)沿 base+X 到')
    print('          底座中心竖直轴线的水平距离')
    dx = parse_float('   输入 dx_m (例如 0.010)：')
    print()
    print('3) dy_m : 同一角点沿 base+Y(正前方/朝相机) 到底座中心轴线的')
    print('          水平距离')
    dy = parse_float('   输入 dy_m (例如 0.220)：')
    print()
    print('4) theta_deg : 板+X 相对 base+X 的逆时针偏转角°（板边缘与')
    print('               base 轴平行可输 0）')
    th = parse_float('   输入 theta_deg (默认 0)：', default=0)
    write_result(dx, dy, z, th)
    print()
    print('已保存: %s' % OUT_YAML)


def write_result(dx, dy, z, th, extra=None):
    data = {
        'method': 'manual',
        'z_plane_m': float(z),
        'dx_m': float(dx),
        'dy_m': float(dy),
        'theta_deg': float(th),
        'note': 'base_link→板坐标系: 平移=(dx_m,dy_m,z_plane_m), '
                '绕Z旋转theta_deg; 板坐标系即 Homography 的 mm 平面',
    }
    if extra:
        data.update(extra)
    save_inyaml(OUT_YAML, data)


# ---------------- 机械臂探测模式 ----------------
class ProbeNode(Node):

    def __init__(self, tool_z):
        super().__init__('board_probe')
        self.tool_z = tool_z
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

    def tip_in_base(self):
        t = self.buf.lookup_transform('base_link', 'gripper_base',
                                      Time())
        tr = t.transform.translation
        return tr.x, tr.y, tr.z + self.tool_z


def probe_mode():
    tool_z_str = input(
        '[i] 指尖相对 gripper_base 的向下落差(m)，默认 0.005：').strip()
    tool_z = float(tool_z_str) if tool_z_str else 0.005
    rclpy.init()
    node = ProbeNode(tool_z)
    p0 = None
    try:
        print('=====================================================')
        print('阶段4 板→机械臂底座 标定 (机械臂探测)')
        print('  需要: 机械臂 TF 树在运行(/joint_states + URDF)')
        print('  步骤(全程你手动把臂移到点位, 我仅读取TF不动作):')
        print('  ① 把指尖对准 plane_mapping.png 黄色圆点=板原点角, 回车')
        print('  ② 移到板 +X 方向(绿箭头指向)上、距原点几百 mm 的一点, 回车')
        print('  请保持两次都以同样姿态垂直下落   q = 退出')
        print('=====================================================')
        while True:
            line = input('>>> ')
            line = line.strip().lower()
            if line in ('q', 'quit', 'exit'):
                return
            if not line:
                try:
                    px, py, pz = node.tip_in_base()
                except Exception as e:
                    print('[!] 读取不到 base_link→gripper_base: %r' % e)
                    print('    请确认机械臂 TF 已启动。')
                    continue
                if p0 is None:
                    p0 = (px, py, pz)
                    print('  已记录原点角 P0 = (%.4f, %.4f, %.4f) m' % p0)
                    print('  现在把指尖移到板+X方向(绿箭头指向)的一点, 回车')
                else:
                    p1 = (px, py, pz)
                    dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                    if dxy < 0.03:
                        print('[!] 距离仅有 %.1f mm，请移到更远的点'
                              % (dxy * 1000.0))
                        continue
                    th = math.degrees(math.atan2(p1[1] - p0[1],
                                                 p1[0] - p0[0]))
                    print('  记录 P1 = (%.4f, %.4f, %.4f) m' % p1)
                    print('  板+X相对base+X偏角 theta = %.1f deg' % th)
                    write_result(p0[0], p0[1], p0[2], th, extra={
                        'method': 'probe',
                        'p0_m': [float(v) for v in p0],
                        'p1_m': [float(v) for v in p1],
                        'probe_tool_z_m': tool_z,
                    })
                    print('已保存: %s' % OUT_YAML)
                    print('按 Ctrl+C 结束 (等号命令显示完成)')
                    p0 = None
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--probe':
        probe_mode()
    else:
        manual_mode()


if __name__ == '__main__':
    main()
