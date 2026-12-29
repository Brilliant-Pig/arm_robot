#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray

import cv2
import numpy as np
import time


from niyundong import (
    ik_position_dls_multistart,
    rad2deg
)



class VisionGrasp(Node):


    def __init__(self):

        super().__init__(
            "vision_grasp_node"
        )


        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/joint_commands",
            10
        )


        self.cap = cv2.VideoCapture(
            0,
            cv2.CAP_V4L2
        )


        self.cap.set(
            cv2.CAP_PROP_FOURCC,
            cv2.VideoWriter_fourcc(*"MJPG")
        )


        self.cap.set(
            cv2.CAP_PROP_FRAME_WIDTH,
            1280
        )


        self.cap.set(
            cv2.CAP_PROP_FRAME_HEIGHT,
            720
        )


        self.get_logger().info(
            "Vision grasp node started"
        )




    # -----------------------------
    # 像素坐标转换机械臂坐标
    # -----------------------------

    def pixel_to_robot(
            self,
            u,
            v
            ):


        """
        这里以后根据标定修改


        u,v:
            pixel


        输出:
            mm

        """

        scale = 0.5


        x = (
            u-640
        )*scale


        y = (
            v-360
        )*scale


        z = 150


        return np.array(
            [
                x,
                y,
                z
            ]
        )




    # -----------------------------
    # OpenCV识别
    # -----------------------------

    def detect_tube(
            self,
            frame
            ):


        gray=cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2GRAY
        )


        blur=cv2.blur(
            gray,
            (7,7)
        )


        _,binary=cv2.threshold(
            blur,
            100,
            255,
            cv2.THRESH_BINARY_INV
        )


        contours,_=cv2.findContours(
            binary,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )


        for c in contours:


            area=cv2.contourArea(c)


            if area<100:
                continue


            M=cv2.moments(c)


            if M["m00"]==0:
                continue


            cx=M["m10"]/M["m00"]
            cy=M["m01"]/M["m00"]


            return cx,cy



        return None




    # -----------------------------
    # 执行抓取
    # -----------------------------

    def grasp(self):


        ret,frame=self.cap.read()


        if not ret:
            return



        result=self.detect_tube(
            frame
        )


        if result is None:

            return



        u,v=result


        self.get_logger().info(
            f"tube pixel {u:.1f},{v:.1f}"
        )



        target=self.pixel_to_robot(
            u,
            v
        )


        self.get_logger().info(
            f"target xyz {target}"
        )



        q,err,ok=ik_position_dls_multistart(
            target,
            verbose=False
        )



        joints=rad2deg(q)


        cmd=Float64MultiArray()


        cmd.data=[

            float(joints[0]),
            float(joints[1]),
            float(joints[2]),
            float(joints[3]),
            float(joints[4]),

            0.0

        ]



        self.publisher.publish(
            cmd
        )


        self.get_logger().info(
            f"send joints {cmd.data}"
        )





def main():

    rclpy.init()


    node=VisionGrasp()


    while rclpy.ok():

        node.grasp()

        rclpy.spin_once(
            node,
            timeout_sec=0.01
        )



    node.destroy_node()

    rclpy.shutdown()



if __name__=="__main__":

    main()