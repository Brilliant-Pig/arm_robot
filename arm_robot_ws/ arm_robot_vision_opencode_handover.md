# Orange Pi 5 Plus 机械臂视觉抓取项目------交接与继续开发说明

> 用途：直接交给 OpenCode / OpenCode Agent 作为项目上下文。Agent
> 不需要依赖之前的聊天记忆；在修改代码前必须先检查当前工作区实际文件。

## 1. 当前项目状态

-   平台：Orange Pi 5 Plus
-   ROS 2 工作区：`~/arm_robot_ws`
-   机械臂控制：**已经确认无误**
-   MindVision 相机：**已经正常采图**
-   ROS 2 图像话题：`/camera/image_raw`
-   当前图像：
    -   `2448 × 2048`
    -   `bgr8`
    -   `frame_id: camera_link`
-   相机颜色/ISP 参数问题：**已经解决，不要重复处理**
-   当前阶段：正式进入"视觉标定 → 坐标转换 → 目标识别 → 抓取"
-   当前尚未完成：**棋盘格标定照片还没有拍**

## 2. 机械臂

机械臂 TF 链已经验证：

``` text
world
└── base_link
    └── link1
        └── link2
            └── link3
                └── link4
                    └── link5
                        └── gripper_base
```

关节：

``` text
joint0
joint1
joint2
joint3
joint4
gripper_joint
```

其中：

-   `joint0`：底部旋转
-   `joint1`～`joint4`：机械臂姿态/伸展
-   `gripper_joint`：夹爪开合

之前确认的主要尺寸：

``` text
base → servo0 中心：41.5 mm
servo0 → servo1 中心：65 mm
servo1 → servo2 中心：120 mm
servo2 → servo3 中心：75 mm
servo3 → servo4 中心：60 mm
servo4 → servo5 中心：55 mm
```

舵机尺寸：

``` text
40 × 20 × 40.5 mm
```

ROS/URDF 使用米：

``` text
41.5 mm = 0.0415 m
```

机械臂零位和控制已经验证，不要为了视觉标定随意修改 URDF 关节轴。

## 3. 当前 ROS 2 状态

检查节点：

``` bash
ros2 node list
```

检查话题：

``` bash
ros2 topic list
```

关节状态：

``` bash
ros2 topic echo /joint_states --once
```

已经确认可以看到：

``` text
joint0
joint1
joint2
joint3
joint4
gripper_joint
```

TF 检查：

``` bash
ros2 run tf2_tools view_frames
```

机械臂 TF 链已经能够正常发布。

如果出现：

``` text
Invalid frame ID "base_link"
```

先检查机械臂相关节点是否启动，不要立即修改 URDF。

## 4. 相机硬件

相机系统中出现：

``` text
MV-GE507GC
```

参数配置文件：

``` text
MV-GE507GC-Group0.config
```

镜头型号：

``` text
MV-LD-16-10M-JT05
```

镜头官方参数：

``` text
焦距：16 mm
靶面：2/3"
像素：1000万
物距：150–1000 mm
光圈：2.0–16
接口：C口
畸变：<0.091%
```

当前相机安装：

-   固定在机械臂外部
-   不随机械臂运动
-   镜头竖直向下
-   最新实测高度约：47 cm = 0.470 m
-   最新实测与机械臂底座水平距离：30.5 cm = 0.305 m
-   左右偏移：0 cm

之前曾经测试过 0.60 m / 0.70 m 的
TF，但那是旧测量值，**以后以最新实际测量值为准**。

## 5. MindVision ROS 2 包

主要包：

``` text
~/arm_robot_ws/src/arm_camera
```

主要源码：

``` text
~/arm_robot_ws/src/arm_camera/src/main.cpp
```

节点：

``` text
mindvision_camera
```

启动：

``` bash
ros2 run arm_camera mindvision_camera
```

编译：

``` bash
cd ~/arm_robot_ws
colcon build --packages-select arm_camera --symlink-install
source install/setup.bash
```

检查图像：

``` bash
ros2 topic list | grep camera
ros2 topic echo /camera/image_raw --once
```

图像已经验证过：

``` text
width: 2448
height: 2048
encoding: bgr8
frame_id: camera_link
step: 7344
```

也可以：

``` bash
rqt_image_view
```

选择：

``` text
/camera/image_raw
```

## 6. MindVision SDK

SDK：

``` text
/home/orangepi/mindvision/linuxSDK_V2.1.0.49202602041120
```

头文件：

``` text
/home/orangepi/mindvision/linuxSDK_V2.1.0.49202602041120/include/CameraApi.h
```

Qt5 Demo：

``` text
~/mindvision/linuxSDK_V2.1.0.49202602041120/demo/QT5_Demo
```

之前排查过：

``` text
CameraLoadParameter
CameraSaveParameter
CameraReadParameterFromFile
CameraSetGain
CameraSetGamma
CameraSetContrast
CameraSetExposureTime
CameraSetOnceWB
```

相机参数问题已经解决。

**后续 Agent 不要再次修改颜色、Gain、Gamma、Contrast、曝光或 ISP
顺序，除非出现新的明确证据。**

## 7. 相机 TF

之前测试过：

``` bash
ros2 run tf2_ros static_transform_publisher 0 0.60 0.70 0 0 0 base_link camera_link
```

但这是旧测量值。

现在最新实际安装是：

``` text
相机高度：0.470 m
水平距离：0.305 m
左右偏移：0
```

如果当前约定：

``` text
x = 右
y = 前
z = 上
```

并且相机位于机械臂正前方，则理论位置可能是：

``` text
x = 0
y = +0.305
z = +0.470
```

但是 OpenCode 在最终写 TF 前必须先检查当前 URDF/base_link
坐标定义，不能只凭猜测。

## 8. camera_link / camera_optical_frame

当前镜头竖直向下。

已经测试过：

``` bash
ros2 run tf2_ros static_transform_publisher 0 0 0 3.14159265359 0 0 camera_link camera_optical_frame
```

以及：

``` bash
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
ros2 run tf2_ros tf2_echo base_link camera_link
```

注意：

`camera_link` 和 `camera_optical_frame` 是两个不同坐标系。

后续必须检查 ROS 相机 optical frame 约定，并确保：

``` text
camera_link
    ↓
camera_optical_frame
```

旋转方向与"镜头竖直向下"实际安装一致。

不要重复叠加错误的 180°旋转。

## 9. 视觉系统最终目标

最终流程：

``` text
相机
 ↓
/camera/image_raw
 ↓
目标识别
 ↓
像素坐标 (u,v)
 ↓
畸变校正
 ↓
工作平面坐标 (X,Y)
 ↓
base_link 坐标
 ↓
IK / MoveIt
 ↓
机械臂移动
 ↓
夹爪
 ↓
完成抓取
```

## 10. 当前最重要的第一步：相机内参标定

当前还没有拍棋盘格照片。

棋盘格：

``` text
10 × 10
每格 1 cm
正方形
打印纸
```

必须先确认：

> "10×10"指的是 10×10 个黑白格，还是 10×10 个内部角点？

如果是：

``` text
10 × 10 个格子
```

则内部角点通常是：

``` text
9 × 9
```

OpenCV 通常应该使用：

``` cpp
cv::Size(9, 9)
```

如果实际是：

``` text
10 × 10 内角点
```

则使用：

``` cpp
cv::Size(10, 10)
```

这一点拍照前确认。

## 11. 棋盘格应该怎么拍

相机：

``` text
固定
镜头竖直向下
高度约 47 cm
```

棋盘格放在机械臂真正工作的平面附近。

建议：

``` text
15～25 张
```

不同位置：

``` text
中心
左上
右上
左下
右下
靠近边缘
不同旋转角度
```

要求：

-   棋盘格清晰
-   角点完整
-   尽量避免反光
-   不严重模糊
-   不被机械臂遮挡
-   每张都尽量让整个棋盘格进入画面

用户已经确认：

> 相机能够完整拍到棋盘格，只会多一些背景。

这完全可以接受。

## 12. 棋盘格标定的目的

用于计算：

``` text
camera matrix
distortion coefficients
```

典型内参：

``` text
fx
fy
cx
cy
```

畸变：

``` text
k1
k2
p1
p2
k3
```

保存为：

``` text
camera_calibration.yaml
```

之后用新图验证去畸变效果。

## 13. 当前场景推荐的视觉方法

因为：

``` text
相机固定
镜头竖直向下
目标位于基本固定的平面
```

第一版不需要直接上复杂 3D 视觉。

推荐：

``` text
单目相机
+
OpenCV 内参标定
+
畸变校正
+
工作平面 Homography
```

流程：

``` text
像素 (u,v)
 ↓
去畸变
 ↓
Homography
 ↓
工作平面 (X,Y)
 ↓
base_link (X,Y,Z)
```

## 14. 工作平面 Homography

完成内参后，在工作平面放置棋盘格/已知尺寸标定板。

建立：

``` text
像素坐标 (u,v)
```

与：

``` text
工作平面坐标 (X,Y)
```

之间的映射：

``` text
[X,Y,1]^T ~ H[u,v,1]^T
```

保存：

``` text
workspace_homography.yaml
```

因为棋盘格每格是：

``` text
1 cm
```

所以可以建立真实尺度。

## 15. 为什么当前场景适合 Homography

当前：

``` text
相机固定
镜头竖直向下
目标在工作台平面
```

所以可以把：

``` text
3D → 2D
```

简化成：

``` text
图像 2D → 工作平面 2D
```

这是当前项目最简单可靠的第一版路线。

## 16. 后续目标识别

不要一开始就上复杂 YOLO。

先使用简单目标验证坐标链，例如：

``` text
颜色块
圆形物体
矩形物体
ArUco
```

先证明：

``` text
识别中心
→
坐标转换
→
机械臂移动到中心上方
```

完全正确。

之后再增加复杂目标识别。

## 17. 推荐增加 arm_vision 包

建议：

``` text
~/arm_robot_ws/src/arm_vision
```

职责：

``` text
相机内参
畸变校正
棋盘格检测
Homography
目标检测
像素坐标转换
机械臂坐标转换
输出目标位姿
```

不要继续把视觉算法全部塞进：

``` text
arm_camera/src/main.cpp
```

推荐结构：

``` text
arm_camera
    ↓
/camera/image_raw
    ↓
arm_vision
    ↓
/target_pose
    ↓
MoveIt / IK
    ↓
arm_controller
```

## 18. 其他项目文件夹职责

### `arm_camera`

``` text
~/arm_robot_ws/src/arm_camera
```

负责：

``` text
MindVision SDK
相机初始化
相机采图
ROS Image 发布
```

不负责：

``` text
目标识别
IK
抓取规划
```

### `arm_hardware`

项目中使用过：

``` bash
ros2 run arm_hardware servo_driver
```

负责真实舵机硬件控制。

如果机械臂持续运动，可以检查：

``` bash
ros2 topic info /joint_commands
```

寻找是否有：

``` text
ik_node
servo_driver
```

等持续发布者。

### `arm_moveit_config`

负责：

``` text
MoveIt
机器人模型配置
planning group
controller 配置
RViz
launch
```

之前使用过：

``` bash
ros2 launch arm_moveit_config demo.launch.py
```

但 Agent 必须先检查当前文件是否真的存在。

检查：

``` bash
find ~/arm_robot_ws/src/arm_moveit_config -maxdepth 2 -type f | sort
```

### URDF / robot description

负责：

``` text
机械臂尺寸
link
joint
joint axis
TF 几何关系
visual
collision
```

不要为了视觉问题随意改。

## 19. 推荐的实验启动顺序

### 编译

``` bash
cd ~/arm_robot_ws
colcon build --symlink-install
source install/setup.bash
```

只改相机：

``` bash
colcon build --packages-select arm_camera --symlink-install
source install/setup.bash
```

### 启动机械臂

以当前实际 launch 文件为准，例如：

``` bash
ros2 launch arm_moveit_config demo.launch.py
```

### 启动相机

``` bash
ros2 run arm_camera mindvision_camera
```

### 检查相机

``` bash
ros2 topic list | grep camera
ros2 topic echo /camera/image_raw --once
```

### 查看图像

``` bash
rqt_image_view
```

选择：

``` text
/camera/image_raw
```

### 检查关节

``` bash
ros2 topic echo /joint_states --once
```

### 检查 TF

``` bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo base_link camera_link
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
```

## 20. 推荐的工作目录

建议创建：

``` text
~/arm_robot_ws/calibration/
```

结构：

``` text
calibration/
├── images/
│   ├── 001.jpg
│   ├── 002.jpg
│   └── ...
├── camera_calibration.yaml
└── workspace_homography.yaml
```

## 21. OpenCode Agent 开发规则

Agent 开始工作时必须先执行：

``` bash
cd ~/arm_robot_ws
find src -maxdepth 3 -type f | sort
ros2 node list
ros2 topic list
ros2 topic info /camera/image_raw
ros2 topic info /joint_states
ros2 run tf2_tools view_frames
```

然后：

1.  先检查实际工程。
2.  不凭空假设文件存在。
3.  修改前备份当前版本。
4.  不修改已经验证正常的机械臂控制。
5.  不重新处理已经解决的相机颜色问题。
6.  视觉算法尽量独立在 `arm_vision`。
7.  每完成一个阶段先测试。
8.  明确区分：
    -   pixel
    -   mm
    -   m
9.  所有 TF 修改都必须明确：
    -   parent
    -   child
    -   translation
    -   rotation
10.  不允许凭猜测修改 URDF 关节轴。

## 22. 推荐开发阶段

### 阶段 1：相机内参

``` text
拍棋盘格
→
检测角点
→
calibrateCamera
→
camera_calibration.yaml
```

### 阶段 2：去畸变验证

``` text
新棋盘格图
→
undistort
→
确认直线基本变直
```

### 阶段 3：工作平面

``` text
棋盘格
→
已知真实坐标
→
Homography
→
workspace_homography.yaml
```

### 阶段 4：TF

建立：

``` text
base_link
 ↓
camera_link
 ↓
camera_optical_frame
```

并与实际安装：

``` text
0.305 m
0.470 m
左右 0
镜头向下
```

一致。

### 阶段 5：目标识别

先简单：

``` text
颜色块 / 圆 / 矩形 / ArUco
```

### 阶段 6：坐标验证

先让夹爪：

``` text
移动到目标正上方
```

暂时不抓。

测量：

``` text
预测位置
vs
实际夹爪位置
```

的误差。

### 阶段 7：自动抓取

``` text
识别
→
坐标
→
移动
→
下降
→
夹爪闭合
→
抬升
→
移动
→
释放
```

## 23. 当前不要做

``` text
❌ 不再折腾相机颜色
❌ 不重新修改 Gain/Gamma/Contrast
❌ 不重新修改已经正常的相机采集
❌ 不在没有标定的情况下把像素直接当机械臂坐标
❌ 不直接上复杂 3D
❌ 不直接上 YOLO
❌ 不一次性修改整个工程
❌ 不把毫米直接写进 ROS TF
```

## 24. 当前真正缺什么

已经完成：

``` text
[✓] 机械臂控制
[✓] ROS2 机械臂基本 TF
[✓] MindVision 相机驱动
[✓] /camera/image_raw
[✓] 2448×2048
[✓] bgr8
[✓] 相机颜色
[✓] 相机固定安装
[✓] 相机高度/水平距离初步测量
```

还缺：

``` text
[ ] 确认棋盘格是 10×10 格子还是 10×10 内角点
[ ] 拍 15～25 张棋盘格
[ ] 相机内参
[ ] 畸变参数
[ ] 去畸变验证
[ ] 工作平面 Homography
[ ] 最终确认 base_link → camera_link
[ ] 最终确认 camera_link → camera_optical_frame
[ ] 像素 → 工作平面坐标
[ ] 工作平面 → base_link
[ ] 简单目标识别
[ ] 视觉坐标精度验证
[ ] 抓取动作
[ ] 完整自动抓取
```

## 25. 给 OpenCode 的直接任务

把下面内容直接作为任务：

``` text
请基于《Orange Pi 5 Plus 机械臂视觉抓取项目——交接与继续开发说明》继续开发。

当前不要修改已经验证正常的机械臂控制和 MindVision 相机颜色/采集部分。

当前阶段只做视觉标定基础设施。

第一步：
1. 检查当前 ~/arm_robot_ws 实际目录结构。
2. 检查 arm_camera 当前代码。
3. 检查 ROS2 topic 和 TF。
4. 创建/规划 calibration 目录。
5. 准备独立的相机内参标定程序。
6. 读取 calibration/images/ 中的棋盘格照片。
7. 使用 OpenCV 检测棋盘格角点。
8. 计算 camera matrix 和 distortion coefficients。
9. 保存 camera_calibration.yaml。
10. 输出 RMS reprojection error。
11. 生成去畸变验证图。
12. 不要假设棋盘格尺寸；当前物理棋盘是 10×10 个格子、每格 1cm，因此通常对应 9×9 内角点，但必须先确认。
13. 不要修改机械臂 URDF。
14. 不要重新处理 MindVision 颜色问题。
15. 完成后再进入 Homography/工作平面标定。

当前实际安装：
- 相机固定在机械臂外部
- 镜头竖直向下
- 相机高度约 47cm
- 相机与机械臂底座水平距离约 30.5cm
- 左右偏移 0cm
- ROS 单位统一使用 m

请先检查工程，不要凭空创建与现有工程冲突的文件。
```

## 26. 最终验收

最终只需要验证：

``` text
[ ] 相机正常启动
[ ] /camera/image_raw 正常
[ ] 相机内参 YAML 已生成
[ ] 畸变参数已生成
[ ] RMS 误差合理
[ ] 去畸变图正常
[ ] Homography 已生成
[ ] base_link → camera_link 正确
[ ] camera_link → camera_optical_frame 正确
[ ] 像素 → 实际坐标误差可接受
[ ] 机械臂能移动到视觉目标上方
[ ] 夹爪能完成抓取
[ ] 完成自动抓取闭环
```

## 27. 当前一句话结论

> **机械臂控制已经完成验证，相机采集已经完成验证，相机颜色问题已经解决，固定外部相机安装已经确定；现在正式进入"棋盘格内参标定
> → 工作平面标定 → 相机/机械臂坐标转换 → 视觉目标定位 →
> 抓取"的阶段。当前最大缺口就是还没有拍棋盘格标定照片。**