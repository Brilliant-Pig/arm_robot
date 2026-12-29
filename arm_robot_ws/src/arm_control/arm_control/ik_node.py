#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray

import numpy as np
import sys
import os


# =====================================================
# 导入 niyundong.py
# =====================================================

sys.path.append(
    os.path.expanduser(
        "~/arm_robot_ws/src/arm_control/arm_control"
    )
)

from niyundong import (
    ik_position_dls_multistart,
    rad2deg
)



# =====================================================
# IK ROS节点
# =====================================================


class IKNode(Node):


    def __init__(self):

        super().__init__(
            "ik_node"
        )


        # 输入目标位置

        self.subscription = self.create_subscription(

            Float64MultiArray,

            "/target_position",

            self.target_callback,

            10
        )



        # 输出关节角

        self.publisher = self.create_publisher(

            Float64MultiArray,

            "/joint_commands",

            10
        )


        self.get_logger().info(
            "IK node started"
        )



    # =================================================
    # 接收目标 xyz
    # =================================================


    def target_callback(self,msg):


        if len(msg.data)!=3:

            self.get_logger().error(
                "target_position needs [x,y,z]"
            )

            return



        target=np.array(

            [
                msg.data[0],
                msg.data[1],
                msg.data[2]
            ],

            dtype=float

        )



        self.get_logger().info(

            f"Target: {target}"

        )



        # ===============================
        # IK计算
        # ===============================


        q_sol,err,ok = ik_position_dls_multistart(

            target,

            verbose=False,

            max_iter=400,

            eps=0.05,

            damping=0.7,

            alpha=0.2

        )



        q_deg = rad2deg(
            q_sol
        )



        self.get_logger().info(

            f"IK result deg: {q_deg}"

        )



        self.get_logger().info(

            f"error={err:.3f}mm"

        )



        if not ok:

            self.get_logger().warn(
                "Joint limit warning"
            )



        # =================================================
        # 发送给舵机
        #
        # 5轴 + gripper
        #
        # =================================================


        command=[

        float(q_deg[0]+servo_offset[0]),

        float(q_deg[1]+servo_offset[1]),

        float(q_deg[2]+servo_offset[2]),

        float(q_deg[3]+servo_offset[3]),

        float(q_deg[4]+servo_offset[4]),

        30.0

        ]



        ros_msg=Float64MultiArray()


        ros_msg.data=command



        self.publisher.publish(
            ros_msg
        )


        self.get_logger().info(

            f"send joint command: {command}"

        )





def main(args=None):


    rclpy.init(
        args=args
    )


    node=IKNode()


    rclpy.spin(node)


    node.destroy_node()


    rclpy.shutdown()




if __name__=="__main__":

    main()