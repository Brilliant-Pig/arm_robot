from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                "/home/orangepi/arm_robot_ws/src/arm_moveit_config/config/ros2_controllers.yaml"
            ],
            output="screen",
        )

    ])