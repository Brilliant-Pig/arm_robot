#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <rclcpp/rclcpp.hpp>

#include <pluginlib/class_list_macros.hpp>

#include "arm_hardware_interface/pca9685.hpp"

#include <map>
#include <vector>
#include <string>
#include <cmath>


namespace arm_hardware
{


class ArmSystem : public hardware_interface::SystemInterface
{


public:


hardware_interface::CallbackReturn on_init(
const hardware_interface::HardwareInfo & info
) override
{

if(
hardware_interface::SystemInterface::on_init(info)
!= hardware_interface::CallbackReturn::SUCCESS
)
{
    return hardware_interface::CallbackReturn::ERROR;
}


for(auto & joint : info_.joints)
{
    commands_[joint.name] = 0.0;
    positions_[joint.name] = 0.0;
    velocities_[joint.name] = 0.0;
}


return hardware_interface::CallbackReturn::SUCCESS;

}




std::vector<hardware_interface::StateInterface>
export_state_interfaces() override
{

std::vector<hardware_interface::StateInterface> states;


for(auto & joint: info_.joints)
{

states.emplace_back(
joint.name,
hardware_interface::HW_IF_POSITION,
&positions_[joint.name]
);


states.emplace_back(
joint.name,
hardware_interface::HW_IF_VELOCITY,
&velocities_[joint.name]
);

}


return states;

}




std::vector<hardware_interface::CommandInterface>
export_command_interfaces() override
{

std::vector<hardware_interface::CommandInterface> commands;


for(auto & joint: info_.joints)
{

commands.emplace_back(
joint.name,
hardware_interface::HW_IF_POSITION,
&commands_[joint.name]
);

}


return commands;

}






hardware_interface::CallbackReturn on_activate(
const rclcpp_lifecycle::State &
)
override
{


if(!pca_.init())
{

RCLCPP_ERROR(
rclcpp::get_logger("ArmSystem"),
"PCA9685 init failed"
);


return hardware_interface::CallbackReturn::ERROR;

}



// ROS初始状态
commands_["joint0"] = 0.0;
commands_["joint1"] = 0.0;
commands_["joint2"] = 0.0;
commands_["joint3"] = 0.0;
commands_["joint4"] = 0.0;
commands_["gripper_joint"] = 0.0;



return hardware_interface::CallbackReturn::SUCCESS;

}







hardware_interface::CallbackReturn on_deactivate(
const rclcpp_lifecycle::State &
)
override
{

return hardware_interface::CallbackReturn::SUCCESS;

}







hardware_interface::return_type write(
const rclcpp::Time &,
const rclcpp::Duration &
)
override
{


std::vector<std::string> joint_names =
{

"joint0",
"joint1",
"joint2",
"joint3",
"joint4",
"gripper_joint"

};





for(int channel=0; channel<6; channel++)
{


auto name = joint_names[channel];



double ros_angle =
commands_[name];

RCLCPP_WARN(
rclcpp::get_logger("ArmSystem"),
"WRITE %s = %f",
name.c_str(),
ros_angle
);

RCLCPP_INFO(
rclcpp::get_logger("ArmSystem"),
"%s = %.3f rad",
name.c_str(),
ros_angle
);




// ROS弧度 转 舵机逻辑角度

// ROS角度转换到舵机角度

double logical_angle;


if(name == "gripper_joint")
{

    // MoveIt revolute:
    // -1.0 ~ 1.0 rad

    double ratio =
        (ros_angle + 1.0) / 2.0;


    if(ratio < 0)
        ratio = 0;

    if(ratio > 1)
        ratio = 1;


    // 映射舵机
    // 0 = 张开
    // 180 = 闭合

    logical_angle =
        ratio * 180.0;


}
else
{

    logical_angle =
        ros_angle * 180.0 / M_PI;

}



RCLCPP_INFO(
rclcpp::get_logger("ArmSystem"),
"CH%d logical %.2f degree",
channel,
logical_angle
);




// 注意：
// 这里不要加100/140/180
// pca9685.cpp负责

pca_.set_angle(
channel,
logical_angle
);


}



return hardware_interface::return_type::OK;

}







hardware_interface::return_type read(
const rclcpp::Time &,
const rclcpp::Duration &
)
override
{


for(auto & cmd : commands_)
{

positions_[cmd.first]
=
commands_[cmd.first];


velocities_[cmd.first]
=
0.0;

}


return hardware_interface::return_type::OK;

}






private:


PCA9685 pca_;


std::map<std::string,double> commands_;

std::map<std::string,double> positions_;

std::map<std::string,double> velocities_;


};




}



PLUGINLIB_EXPORT_CLASS(
arm_hardware::ArmSystem,
hardware_interface::SystemInterface
)