#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray

import time
import json
import os

from smbus import SMBus


# =====================================================
# PCA9685
# =====================================================

PCA9685_ADDR = 0x40
I2C_BUS = 2

FREQ = 50

MODE1 = 0x00
PRESCALE = 0xFE
LED0_ON_L = 0x06


# =====================================================
# Servo PWM
# =====================================================

PULSE_MIN = 500.0
PULSE_MAX = 2500.0



# =====================================================
# 机械臂逻辑角
# =====================================================

LOGICAL_ZERO = 90


JOINT_LIMITS = {

    0:(10,160),
    1:(30,160),
    2:(10,180),
    3:(30,160),
    4:(30,160),
    5:(0,130)

}



# =====================================================
# calibration
# =====================================================

def load_calibration():

    filename = os.path.join(
        os.path.dirname(__file__),
        "calib_servo.json"
    )


    try:

        with open(filename,"r") as f:
            return json.load(f)

    except:

        print(
            "Warning: calib_servo.json not found"
        )

        return {}




# =====================================================
# PCA9685 Driver
# =====================================================


class PCA9685:


    def __init__(self):

        self.bus = SMBus(I2C_BUS)

        self.reset()



    def reset(self):

        """
        PCA9685 wake up
        """

        mode = self.bus.read_byte_data(
            PCA9685_ADDR,
            MODE1
        )


        # 清sleep
        self.bus.write_byte_data(
            PCA9685_ADDR,
            MODE1,
            mode & 0xEF
        )

        time.sleep(0.01)



    def set_frequency(self,freq):


        prescale = int(
            25000000 /
            (4096*freq)
            -1
        )


        oldmode = self.bus.read_byte_data(
            PCA9685_ADDR,
            MODE1
        )


        # sleep
        self.bus.write_byte_data(
            PCA9685_ADDR,
            MODE1,
            (oldmode & 0x7F) | 0x10
        )


        time.sleep(0.005)



        # prescale

        self.bus.write_byte_data(
            PCA9685_ADDR,
            PRESCALE,
            prescale
        )


        time.sleep(0.005)



        # wake

        self.bus.write_byte_data(
            PCA9685_ADDR,
            MODE1,
            oldmode & 0xEF
        )


        time.sleep(0.005)



        # restart + auto increment

        self.bus.write_byte_data(
            PCA9685_ADDR,
            MODE1,
            (oldmode & 0xEF) | 0xA1
        )


        time.sleep(0.01)



    def set_pwm(self,channel,on,off):


        reg = LED0_ON_L + 4*channel


        self.bus.write_i2c_block_data(

            PCA9685_ADDR,

            reg,

            [

                on & 0xff,
                (on>>8)&0xff,

                off &0xff,
                (off>>8)&0xff

            ]
        )




    def all_off(self):

        for ch in range(16):

            self.set_pwm(
                ch,
                0,
                0
            )




# =====================================================
# PWM conversion
# =====================================================


def angle_to_pwm(angle):


    if angle <0:
        angle=0


    if angle>180:
        angle=180



    us = (

        PULSE_MIN

        +

        angle/180.0 *

        (PULSE_MAX-PULSE_MIN)

    )


    pwm = int(
        us*4096/20000
    )


    return pwm




def logical_to_servo(angle):

    return angle + LOGICAL_ZERO





# =====================================================
# ROS2 node
# =====================================================


class ServoDriver(Node):


    def __init__(self):


        super().__init__(
            "servo_driver"
        )


        self.pca=PCA9685()


        self.pca.set_frequency(
            FREQ
        )


        self.pca.all_off()


        self.calib=load_calibration()



        self.subscription=self.create_subscription(

            Float64MultiArray,

            "/joint_commands",

            self.command_callback,

            10

        )


        self.get_logger().info(
            "Servo driver started"
        )





    def calibration(self,ch,angle):


        key=str(ch)


        if key not in self.calib:

            return angle



        a=self.calib[key]["a"]
        b=self.calib[key]["b"]


        return (
            angle-b
        )/a





    def move_servo(self,ch,logical_angle):


        low,high=JOINT_LIMITS[ch]


        if logical_angle < low:

            logical_angle=low


        if logical_angle > high:

            logical_angle=high




        physical = logical_to_servo(
            logical_angle
        )



        send_angle=self.calibration(
            ch,
            physical
        )



        pwm=angle_to_pwm(
            send_angle
        )



        self.pca.set_pwm(
            ch,
            0,
            pwm
        )



        self.get_logger().info(

            f"CH{ch}: "
            f"logical={logical_angle:.1f} "
            f"physical={physical:.1f} "
            f"servo={send_angle:.1f} "
            f"PWM={pwm}"

        )





    def command_callback(self,msg):


        data=msg.data


        if len(data)!=6:

            self.get_logger().error(
                "Need 6 joint values"
            )

            return



        for i in range(6):

            self.move_servo(
                i,
                data[i]
            )

            time.sleep(0.2)






# =====================================================
# main
# =====================================================


def main(args=None):


    rclpy.init(
        args=args
    )


    node=ServoDriver()


    rclpy.spin(node)



    node.destroy_node()


    rclpy.shutdown()




if __name__=="__main__":

    main()