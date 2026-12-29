from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder(
            "arm_robot",
            package_name="arm_moveit_config"
        )
        .robot_description(
            file_path="config/arm_robot.urdf.xacro"
        )
        .robot_description_semantic(
            file_path="config/arm_robot.srdf"
        )
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml"
        )
        .planning_pipelines(
            pipelines=["ompl"]
        )
        .to_moveit_configs()
    )


    moveit_config.robot_description_kinematics = {
        "arm": {
            "kinematics_solver":
            "kdl_kinematics_plugin/KDLKinematicsPlugin",

            "kinematics_solver_search_resolution": 0.005,

            "kinematics_solver_timeout": 0.1
        }
    }


    demo_launch = generate_demo_launch(
        moveit_config
    )


    return demo_launch