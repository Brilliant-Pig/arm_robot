cmake_minimum_required(VERSION 3.8)

project(arm_hardware_interface)


find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)

find_package(hardware_interface REQUIRED)

find_package(pluginlib REQUIRED)

find_package(Threads REQUIRED)


add_library(
arm_system
SHARED
src/arm_system.cpp
src/pca9685.cpp
)

target_include_directories(
arm_system
PUBLIC
include
)

ament_target_dependencies(
arm_system
rclcpp
hardware_interface
pluginlib
)

target_link_libraries(
arm_system
i2c
)

pluginlib_export_plugin_description_file(
hardware_interface
arm_hardware.xml
)



install(
TARGETS arm_system
DESTINATION lib
)



install(
FILES arm_hardware.xml
DESTINATION share/${PROJECT_NAME}
)



ament_package()