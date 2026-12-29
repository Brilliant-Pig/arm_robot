cmake_minimum_required(VERSION 3.8)

project(arm_camera)


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# --------------------------------------------------
# ROS2
# --------------------------------------------------

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)

find_package(sensor_msgs REQUIRED)

find_package(cv_bridge REQUIRED)


# --------------------------------------------------
# OpenCV
# --------------------------------------------------

find_package(OpenCV REQUIRED)


# --------------------------------------------------
# MindVision SDK
# --------------------------------------------------

set(MINDVISION_SDK
    /home/orangepi/mindvision/linuxSDK_V2.1.0.49202602041120
)


include_directories(
    ${MINDVISION_SDK}/include
)


link_directories(
    ${MINDVISION_SDK}/lib/arm64
)


# --------------------------------------------------
# Camera node
# --------------------------------------------------

add_executable(
    mindvision_camera
    src/main.cpp
)


ament_target_dependencies(
    mindvision_camera

    rclcpp

    sensor_msgs

    cv_bridge
)


target_link_libraries(
    mindvision_camera

    ${OpenCV_LIBS}

    MVSDK
)


# --------------------------------------------------
# Install
# --------------------------------------------------

install(
    TARGETS
    mindvision_camera

    DESTINATION
    lib/${PROJECT_NAME}
)


ament_package()