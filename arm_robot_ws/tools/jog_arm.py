#!/usr/bin/env python3
"""Jog the 5 arm joints by sending a slow JointTrajectory.

Angles use the URDF/ros2_control convention: 0 deg = arm vertical up.
Because the arm has no encoders, /joint_states only mirrors the last command,
so this tool reads it as the current target and applies deltas on top.

Usage (demo.launch.py must be running):
  python3 tools/jog_arm.py joint1=+10 joint3=-5      # relative, degrees
  python3 tools/jog_arm.py --abs joint0=0 joint1=0   # absolute, degrees
"""

import argparse
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ["joint0", "joint1", "joint2", "joint3", "joint4"]
TOPIC = "/arm_controller/joint_trajectory"


def normalize(name):
    name = name.strip()
    if name.startswith("j") and name[1:].isdigit():
        return "joint" + name[1:]
    return name


def main():
    parser = argparse.ArgumentParser(description="Jog arm joints (degrees, 0=vertical up)")
    parser.add_argument("moves", nargs="*", help="joint=deg, e.g. joint1=+10")
    parser.add_argument("--abs", action="store_true", help="absolute instead of delta (deg)")
    parser.add_argument("--sec", type=float, default=2.5, help="trajectory duration seconds")
    args = parser.parse_args()

    if not args.moves:
        parser.error("give at least one move, e.g. joint1=+10")

    rclpy.init()
    node = Node("jog_arm")

    latest = {"msg": None}

    def cb(msg):
        latest["msg"] = msg

    node.create_subscription(JointState, "/joint_states", cb, 10)

    while latest["msg"] is None:
        rclpy.spin_once(node, timeout_sec=0.2)

    js = latest["msg"]
    current = {n: float(p) for n, p in zip(js.name, js.position)}
    target_deg = {j: math.degrees(current.get(j, 0.0)) for j in ARM_JOINTS}

    for item in args.moves:
        key, sep, val = item.partition("=")
        if not sep:
            raise SystemExit(f"bad move '{item}', expected joint=deg")
        key = normalize(key)
        if key not in target_deg:
            raise SystemExit(f"unknown joint '{key}' (use joint0..joint4)")
        v = float(val)
        target_deg[key] = v if args.abs else target_deg[key] + v

    traj = JointTrajectory()
    traj.joint_names = list(ARM_JOINTS)
    point = JointTrajectoryPoint()
    point.positions = [math.radians(target_deg[j]) for j in ARM_JOINTS]
    point.time_from_start.sec = int(args.sec)
    point.time_from_start.nanosec = int(round((args.sec - int(args.sec)) * 1e9))
    traj.points.append(point)

    pub = node.create_publisher(JointTrajectory, TOPIC, 10)
    while pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)

    pub.publish(traj)
    node.get_logger().info(
        "sent target: " + ", ".join(f"{j}={target_deg[j]:+.1f}" for j in ARM_JOINTS)
    )

    rclpy.shutdown()


if __name__ == "__main__":
    main()
