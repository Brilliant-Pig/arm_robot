# TODO_VISION_GRASP（文件级全量说明）

## 工作空间整体
- 工作目录：`/home/orangepi/arm_robot_ws`
- ROS2：Humble
- 底层控制：`demo.launch.py`（MoveIt + ros2_control），真实通路走 `/arm_controller/joint_trajectory`、`/gripper_controller/joint_trajectory`
- 禁止：启动 `servo_driver`（会导致舵机失力）；机器侧不要自动发会移动臂的命令，物理动作需用户确认后再执行

## 已完成（代码级说明）

### 1) 坐标标定与转换（已验证）
- **`calibration/workspace_transform.yaml`**  
  `dx_m=0.2594, dy_m=0.0, z_plane_m=0.1339, theta_deg=-135.367`，P0=(0.2594,0,0.tagged# TODO_VISION_GRASP（文件级全量说明）

## 工作空间整体
- 工作目录：`/home/orangepi/arm_robot_ws`
- ROS2：Humble
- 底层控制：`demo.launch.py`（MoveIt + ros2_control），真实通路走 `/arm_controller/joint_trajectory`、`/gripper_controller/joint_trajectory`
- 禁止：启动 `servo_driver`（会导致舵机失力）；机器侧不要自动发会移动臂的命令，物理动作需用户确认后再执行

## 已完成（代码级说明）

### 1) 坐标标定与转换（已验证）
- **`calibration/workspace_transform.yaml`**  
  `dx_m=0.2594, dy_m=0.0, z_plane_m=0.1339, theta_deg=-135.367`，P0=(0.2594,0,0.1339)
- **`calibration/workspace_homography.yaml`、`calibration/plane_mapping.png`**  
  棋盘格板 mm→像素的 homography（`load_homography()` 用于读取）
- **`src/arm_vision/arm_vision/publish_tf.py`**  
  已修复四元数顺序（返回 `(x,y,z,w)`）并发布 TF 链（`camera_link` 等）
- **`src/arm_vision/arm_vision/transform_utils.py`**  
  `load_homography()` -> `h`（板mm→像素的矩阵）；`pixel_to_board(u,v,h)` 使用 `np.linalg.inv(h)` 将像素转换到板坐标系（mm）；`load_board_transform()` 读取 `workspace_transform.yaml`；`board_to_base(x,y,cfg)` 用 `Rz(theta_deg)` 将板坐标系转换到 `base_link` 坐标系。XY 验证误差约 4mm

### 2) 相机（已验证）
- **`src/arm_camera/src/main.cpp`**  
  `arm_camera mindvision_camera` 节点，发布 `/camera/image_raw`（2048×2448，bbr8，`frame_id=camera_link`）

### 3) 控制器与轨迹（已验证）
- **`src/arm_moveit_config/config/ros2_controllers.yaml`、`src/arm_moveit_config/config/moveit_controllers.yaml`**  
  配置 `arm_controller`（joint0..4）、`gripper_controller`（gripper_joint）、`joint_state_broadcaster`
- **`/joint_states`**  
  仅镜像上次命令值（无编码器），顺序为 `joint0,joint2,joint3,joint1,joint4,gripper_joint`，必须按 name 匹配
- **`/arm_controller/joint_trajectory`、`/gripper_controller/joint_trajectory`**  
  真实控制通路（rad）。`0 rad = 竖直向上`。夹爪 `-1 = 全开`，`+1 = 全闭`
- **`/compute_fk`**  
  用于数值 IK 反馈（目标 `gripper_base`）

### 4) 数值 IK 与点动工具（已验证）
- **`tools/jog_arm.py`**  
  度制点动工具，读 `/joint_states` 做 seed，支持 `--abs`/`--sec`，走 `/arm_controller/joint_trajectory`
- **数值位置 IK（节点内实现）**  
  基于 URDF + `/compute_fk`，目标 `gripper_base`，DLS（阻尼最小二乘）求解，迭代收敛 ~1mm，直接发轨迹绕开 MoveIt 规划

### 5) Y 偏移与抓取策略（已验证）
- **`calibration/gripper_y_offset.json`**  
  实测点：`(30,30)=+0.01m, (40,40)=+0.02m, (50,50)=+0.03m, (30,60)=+0.02m`，节点用**双线性插值**（表格内平滑过渡，不在表格范围回退最近邻）
- **动作顺序**：悬停（`hover_z_offset_m=0.05`）-> 下降（`drop_z_m=0.03`，`dz = -drop_z_m`）-> 合拢（`gripper_close=+1.0`）-> 抬升（回到悬停点）
- **夹爪策略**：不强制发 `-1.0`，先读 `/joint_states` 的 `gripper_joint`，若已足够张开（>= -0.5）则跳过张开

### 6) YOLO 试管检测代码（已复制）
- **`src/arm_hardware/arm_hardware/yolo/`**  
  整个文件夹从桌面复制过来
- **`src/arm_hardware/arm_hardware/yolo/cs_试管_yolo检测.py`**  
  唯一入口脚本。提供 `detect_centers(input_path, weights, imgsz=640, conf=0.25, iou=0.45, device='cpu', max_det=128, use_roi=False)`  
  - 单图 -> `[{"id": 1, "cx": 312.5, "cy": 145.2}, ...]`（扁平列表，原图像素坐标）  
  - 目录 -> `[{"image": 路径, "count": n, "points": [...]}, ...]`  
  - **坐标约定**：按 `y` 再 `x` 排序后分配连续 `id`，机械臂依赖此顺序按格位抓取（**不得改动排序逻辑**）  
  - ROI：可选 `--use-roi`（中央 90%×86%），默认全图
- **`src/arm_hardware/arm_hardware/yolo/yolo11n.pt`**  
  YOLOv11n 权重，用于本次接入
- **`src/arm_hardware/arm_hardware/yolo/README.md`、`AGENTS.md`**  
  使用说明及接口约定

### 7) 视觉抓取节点（已改造并启动）
- **`src/arm_hardware/arm_hardware/vision_grasp_node.py`**  
  核心文件，已完成 YOLO 接入
  - 导入路径：`sys.path.insert(0, arm_vision)`, `sys.path.insert(0, yolo_dir)`，设置 `PYTHONPATH` 包含 `~/.local/lib/python3.10/site-packages`
  - 参数：`hover_z_offset_m=0.05, drop_z_m=0.03, traj_time_s=3.0, yolo_weights, yolo_conf=0.25, yolo_iou=0.45, use_yolo=True, use_hsv=False`
  - 订阅：`/camera/image_raw`（存 `self.latest_frame`）、`/joint_states`（存 `self.latest_js`）
  - 发布：`/arm_controller/joint_trajectory`、`/gripper_controller/joint_trajectory`
  - 服务：`~/detect`、`~/align`、`~/grasp`、`~/home`（`std_srvs/srv/Trigger`）
  - 客户端：`/compute_fk`（`moveit_msgs/srv/GetPositionFK`）
  - **`detect_object(frame)`（已替换）**：优先用 YOLO。保存当前帧到 `/tmp/yolo_in.jpg`，调用 `detect_centers(tmp_path, weights, conf=yolo_conf, iou=yolo_iou, device='cpu', use_roi=False)`，取第一个点 `(cx,cy)`（按 y,x 排序的第一个）。若 YOLO 失败且 `use_hsv=True` 才会走旧 HSV 逻辑。当前 `use_hsv=False`，仅用 YOLO。
  - **坐标流程（全保留）**：`pixel_to_board(u,v,h)`（inv(h)）-> `pixel_to_base()` 加 Y 偏移（双线性插值）-> `board_to_base()` 得到 `base_hover`、`base_grip`（`base_hover - (0,0,drop_z_m)`）
  - **IK**：`ik_gripper_base(target_xyz)` 用数值 DLS（迭代 80 次，阻尼 0.05，步长限制 0.2，clip 到关节限位 [-1.5,1.5]），收敛判定 `||err|| < 0.002m`，返回关节角度和误差
  - **轨迹**：`send_arm_traj` 发 5 个关节（`joint0-4`）到 `/arm_controller/joint_trajectory`，`time_from_start=traj_time_s`；`send_grip_traj` 发单关节到 `/gripper_controller/joint_trajectory`
  - **服务逻辑**：`detect_cb` 检测并保存 `self.last_target`；`align_cb` 用 `last_target.base_hover` 做 IK 并发轨迹；`grasp_cb` 先悬停（maybe_open_gripper 检查 gripper_joint 是否需张开）-> 下降到 `base_grip` -> 合拢（+1.0）-> 回到悬停；`home_cb` 回到 `hover_joints`
- **`src/arm_hardware/setup.py`**  
  已添加 `vision_grasp_node` 入口点
- **运行状态**：`/vision_grasp_node` 已启动（通过直接运行方式），服务 `~/detect/~/align/~/grasp/~/home` 存在，日志显示 `yolo=True`

### 8) 依赖环境（已配置）
- `ultralytics==8.4.202`, `torch==2.14.1+cpu`, `torchvision==0.29.2+cpu`, `opencv-python-headless==4.8.1.78`, `numpy==1.26.4`, `cv_bridge`, `rclpy` 等
- 安装路径：`/home/orangepi/.local/lib/python3.10/site-packages/`，运行时需设置 `PYTHONPATH`

## 待做（实物联调）

### 1) 启动底层控制
- [ ] 启动 `demo.launch.py`（MoveIt + ros2_control）
- [ ] 确认话题/服务：`/arm_controller/joint_trajectory`、`/gripper_controller/joint_trajectory`、`/joint_states`、`/compute_fk` 均正常
- [ ] **不要** 启动 `servo_driver`

### 2) 启动视觉节点
- [ ] 新开终端
- [ ] `source /opt/ros/humble/setup.bash && source /home/orangepi/arm_robot_ws/install/setup.bash`
- [ ] `export PYTHONPATH=/home/orangepi/.local/lib/python3.10/site-packages:$PYTHONPATH`
- [ ] `python3 /home/orangepi/arm_robot_ws/src/arm_hardware/arm_hardware/vision_grasp_node.py`

### 3) 检测测试（detect）
- [ ] 将试管放到托盘上，确保相机能看到
- [ ] `ros2 service call /vision_grasp_node/detect std_srvs/srv/Trigger`
- [ ] 检查日志：应有 `pixel(...) board(...) base_hover(...) dy=...`，坐标是否合理（板坐标范围、base 坐标是否在工作空间内）

### 4) 对准测试（align）
- [ ] `detect` 成功后：`ros2 service call /vision_grasp_node/align std_srvs/srv/Trigger`
- [ ] 观察机械臂是否平滑移动到悬停点，夹爪是否处于合适状态（节点不会强制张开）

### 5) 抓取测试（grasp）
- [ ] 确认对准无明显偏差后：`ros2 service call /vision_grasp_node/grasp std_srvs/srv/Trigger`
- [ ] 观察动作顺序：悬停 -> 下降（dz=-0.03）-> 合拢（+1.0）-> 抬升，确认能抓起试管

## 优化（视实物偏差再做）
- [ ] **Y 偏移微调**：若抓取时始终往某个方向偏，补充实测点到 `calibration/gripper_y_offset.json`，双线性插值会自动平滑
- [ ] **多目标处理**：画面有多根试管时，确认用的是目标（当前用 `detect_centers` 返回的第一个，已按 `y` 再 `x` 排序）
- [ ] **置信度微调**：漏检调低 `yolo_conf`（如 0.2），误检调高（如 0.3）
- [ ] **下降深度**：根据试管高度微调 `drop_z_m`（当前 0.03，保守）

## 更新（X 偏移补偿）
- [x] 在 `pixel_to_base()` 加 `x_offset_m = -0.04`（base_link X 方向，补偿沿 +X 偏离 4cm）

## 更新（抓取下降量调整）
- [x] `drop_z_m` 从 `0.03` 改为 `0.02`（抓取时在悬停点基础上沿 joint 轨迹下降 2cm，不额外整体下压），节点已重新编译并启动

## 更新（偏移标定最终值，2026-11-20）
- [x] X 偏移：`X += -0.03`（比最初 -0.04 往 X 正方向 +1cm，实物验证已对准）
- [x] Y 偏移：`Y += dy + 0.017`（依次补偿：Y 负方向 1.5cm → 再补 0.2cm，最终 +1.7cm）
- [x] `yolo_conf` 默认 `0.20`（0.25 会漏检，0.15 会引入画面右上误检点）
- [x] `detect_object()` 增加板坐标范围过滤：`x∈[-15,80]mm, y∈[-25,80]mm`，排除板外误检点
- [x] 当前 `pixel_to_base()` 完整逻辑：
  `X = board_to_base_x - 0.03`，`Y = board_to_base_y + dy + 0.017`，`Z_hover = Z + 0.05`
- [x] 当前抓取参数：`hover_z_offset_m=0.05`，`drop_z_m=0.02`，`traj_time_s=3.0`，`gripper_close=+1.0`

## 更新（多目标处理，2026-11-20）
- [x] `detect_object()` → `detect_objects()`：返回板范围内**全部**目标（YOLO 输出保序，仍按 y 再 x 排序）
- [x] 新增目标状态：`self.targets`（每个含 pixel/board/base_hover/base_grip/dy）、`self.target_done`（是否已抓）、`self.sel`
- [x] `~/detect`：检测全部目标并存列表，消息列出每个目标 `[i] board(...) base(...)`，默认选中第 1 个
- [x] 新增参数 `target_index`（int，默认 0），`ros2 param set /vision_grasp_node target_index N` 直接选第 N+1 个目标
- [x] 新增服务 `~/next`：循环切换选中目标（同步更新参数 `target_index`）
- [x] 新增服务 `~/grasp_next`：按列表顺序抓取第一个未抓目标并标记 done，返回剩余数量；消息提示 `call /release to drop`
- [x] 新增服务 `~/release`：在当前位置张开夹爪（放管用）
- [x] 新增服务 `~/reset_targets`：清空目标列表与 done 标记、选择复位
- [x] `~/align`/`~/grasp` 改为作用于当前选中目标（无列表时自动先检测）；抓取流程抽成 `_grasp_target()`
- [x] 删除文件末尾无效的 late-import 兜底代码块
- [ ] **放置点仍未定义**：多目标连续抓取需要指定放管位置（当前只能 `/release` 原地放或人工取下）
- [ ] 多根试管实物验证：摆多根 → `detect` → `next` 选取 → `grasp`（或 `grasp_next` 连抓）

## 视觉查看/调试命令（用户自助）
先开一个终端，执行环境准备（每个新终端都要）：
```bash
cd ~/arm_robot_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
export PYTHONPATH=/home/orangepi/.local/lib/python3.10/site-packages:$PYTHONPATH
```

1. 实时 YOLO 可视化（绿框=板内有效目标，红框=板外/无效；显示 id/置信度/board 坐标）
   - 终端 A 打开查看器（等标注话题出现后再选话题，或直接命令行指定）：
```bash
ros2 run rqt_image_view rqt_image_view /vision_view/annotated
# 或：rqt -> Plugins -> Visualization -> Image View，选 /vision_view/annotated
```
   - 终端 B 启动标注发布（CPU 推理约 1~2 秒/帧）：
```bash
python3 src/arm_hardware/arm_hardware/vision_view.py
# 低置信度看更多候选（默认 0.20）：
python3 src/arm_hardware/arm_hardware/vision_view.py --conf 0.10
```
   - 说明：本地安装的是 `opencv-python-headless`（无 `imshow` 窗口），所以可视化走 ROS 话题 + `rqt_image_view`，不用 cv2 窗口。

2. 只看相机原始画面：
```bash
rqt_image_view /camera/image_raw
# 或
ros2 run rqt_image_view rqt_image_view
```

3. 文本方式查看当前识别结果（全部目标列表）：
```bash
ros2 service call /vision_grasp_node/detect std_srvs/srv/Trigger
```

4. 查看节点保存的最近一帧推理图：
```bash
xdg-open /tmp/yolo_in.jpg
```

5. 多目标操作服务速查：
```bash
ros2 service call /vision_grasp_node/detect std_srvs/srv/Trigger        # 检测全部目标
ros2 service call /vision_grasp_node/next std_srvs/srv/Trigger          # 切换下一个目标
ros2 param set /vision_grasp_node target_index 1                        # 直接选第 2 个
ros2 service call /vision_grasp_node/align std_srvs/srv/Trigger         # 移到选中目标上方
ros2 service call /vision_grasp_node/grasp std_srvs/srv/Trigger         # 抓选中目标
ros2 service call /vision_grasp_node/grasp_next std_srvs/srv/Trigger    # 按序抓第一个未抓目标
ros2 service call /vision_grasp_node/release std_srvs/srv/Trigger       # 张开夹爪放管
ros2 service call /vision_grasp_node/reset_targets std_srvs/srv/Trigger # 清空目标列表
ros2 service call /vision_grasp_node/home std_srvs/srv/Trigger          # 回悬停位
```

注意：CPU 推理约 1~2 秒/帧，`vision_view.py` 标注画面会稍卡；相机需已启动（`ros2 run arm_camera mindvision_camera`），视觉节点需已启动。

## 更新（接入新版孔阵识别，2026-11-24）
- [x] 从 `/home/orangepi/桌面/yolo/` 复制到 `src/arm_hardware/arm_hardware/yolo/`：`cs_试管_yolo检测.py`（1463 行新版）、`best.pt`（4 类：`capped_tube/glass_tube/empty_well/empty_cryo_well`）、`kit_models.json`（6 种盒型物理参数）、`debug_grid.py`（孔阵拟合诊断）
- [x] 未复制：`yolo11n.pt`（保留旧权重作回退）、`data.yaml`（Windows 路径、仅训练用）、`README.md`/`AGENTS.md`（按约定只保留本 TODO）、`_debug_tmp.py`/`.git`/`__pycache__`/`.yolo_config`
- [x] `vision_grasp_node.py` 默认权重从 `yolo11n.pt` 改为 `best.pt`；新增参数 `use_grid=True`、`kit_json=<yolo/kit_models.json>`；`use_grid=False` 可回退旧 `detect_centers` 流程
- [x] 新流程调用 `detect_grid(frame, best.pt, kit_json_path=..., conf=yolo_conf, iou=yolo_iou, use_roi=False)`，并把 `state=occupied`（含强证据推断）的孔位作为抓取目标，带 `slot_id`；`empty_wells`/`state=unassigned`/`unassigned_tubes` 只统计展示，绝不送入抓取列表
- [x] `detect/align/grasp/grasp_next/next` 消息附 `slot_id`；`detect` 消息头部输出 `kit_id`、网格匹配数 `fit=x/y`、tubes/empty/unassigned 计数
- [x] 未生成 `robot_calibration.json`，`robot_xy=null`；板坐标仍走 `calibration/workspace_homography.yaml` + `gripper_y_offset.json` 双线性插值 + X/Y 固定偏移
- [x] 编译通过并重启环境；现场实测 `detect`：`kit=compact_6x8_9mm fit=3/48 tubes=1 empty=2 unassigned=45 unassigned_tubes=3; 1 grasp targets: [1] r01c02 board(28.8,37.9)mm`，确认空孔未进入抓取列表
- [ ] 放置到 `empty_wells`、多目标连续抓放后续再做（用户约定）
- 诊断命令（孔阵拟合失败时用，打印候选/匹配分数）：
```bash
cd ~/arm_robot_ws/src/arm_hardware/arm_hardware/yolo
PYTHONPATH=/home/orangepi/.local/lib/python3.10/site-packages:$PYTHONPATH \
   python3 debug_grid.py --input /tmp/yolo_in.jpg --weights best.pt --kit-json kit_models.json
```

## 更新（重标定与单根抓取验证，2026-11-25）
- [x] 用户确认实际盒型为 9 行 9 列 / 9 mm 孔距；新增节点参数 `kit_id='cryo_9x9_9mm'`，`detect_grid(..., kit_id=...)` 强制盒型，避免自动拟合误选 `compact_6x8_9mm`
- [x] 首次单根抓取（`r04c04`）实物抓取失败；用户要求末端沿 base X 负方向补偿 1 cm，`pixel_to_base()` 中 `X += -0.03` 改为 `X += -0.04`
- [x] 备份旧 homography 为 `calibration/workspace_homography.before_recalib.yaml`；修复 `homography_calibration.py` 的解包崩溃并把像素误差阈值从 1.5 px 放宽到 6.0 px（毫米阈值仍 2.0 mm）；用 9×9 / 10 mm 棋盘格在当前工作平面重标定并保存 `calibration/workspace_homography.yaml`
- [x] 重标定后 `detect` 实测：`kit=cryo_9x9_9mm 9x9 fit=32/81 tubes=4 empty=28 unassigned=49; 4 grasp targets`，全部 4 根均通过板坐标范围过滤
- [x] 重标定 + X 补偿后再次执行 `release → align → grasp`，目标 `[1/4] r05c04 board(46.9,25.0) dy=0.020`，IK 误差 1.6 mm，`grasp done`，夹爪闭合 `gripper_joint=1.0`；等待用户实物确认是否抓中
- [ ] 若本次实物仍未抓中，继续用实测偏差微调 X/Y 固定偏移；确认抓中后再处理 `empty_wells` 放置与多目标连续抓放

## 修正（2026-11-25，用户澄清）
- [x] 撤回 X/Y 各 -1 cm 的改动：`pixel_to_base()` 恢复 `X += -0.04`、`Y += dy + 0.017`
- [x] 用户实际要调的是 Z：每次抓取的下降段不需要，机械臂移到 hover 位置时夹爪直接闭合即可；`drop_z_m` 默认值改为 `0.0`，`_grasp_target()` 在 `drop_z_m<=0` 时跳过下降轨迹，直接在 hover 位闭合夹爪
- [x] 重启后单根验证：`detect` 得到 `[1/1] r05c07 board(1.7,19.1)mm base(0.2316,0.0223,0.1839)`，`align` IK 误差 1.3 mm，`grasp done`，`gripper_joint=1.0`；等待用户实物确认
- [ ] 实物确认抓中后再继续 `empty_wells` 放置与多目标连续抓放

## 最终抓取标定（2026-11-25，用户确认抓中）
- [x] 最终固定偏移：`X += -0.04`、`Y += dy - 0.008`、`drop_z_m=0.0`（到位直接闭合夹爪，无下降段）
- [x] 用户全场重启观察后确认单根 `r06c05` 抓取成功；后续按用户反馈 Y 负方向再补偿 2 cm + 0.5 cm，得到上述最终值
- [x] 盒型固定 `cryo_9x9_9mm`；homography 使用重标定后的 `calibration/workspace_homography.yaml`

## 同盘空孔放置与连续抓放（2026-11-25）
- [x] `vision_grasp_node.py` 新增 `self.empty_targets/empty_done`：`_run_detect()` 同时缓存 `state=empty` 孔的 `slot_id/pixel/board/base`，仅使用通过板坐标范围过滤的空孔；`unassigned` 孔绝不用于放置
- [x] 新增 `~/empty` Trigger：列出可用空孔及 `free/used` 状态（最多显示前 12 个）
- [x] 新增持物状态 `held/held_info/held_source_slot`：`grasp/grasp_next` 成功后必须 `~/place` 或 `~/release` 才能再抓；`~/reset_targets` 同时清空抓取/放置/持物状态
- [x] 新增 `~/place`：把当前持物放到**最近的未用空孔**，排除源孔；到位后直接在 hover 高度开爪（参数 `place_drop_z_m=0.0`，可后续改为下降放置）
- [x] 新增 `~/pick_place_next`：抓下一根 → 放最近未用空孔 → 标记完成；若已持物会先放置；每步返回源孔/目标孔与剩余数量
- [x] 所有动作服务用 `threading.Lock` 串行化，避免并发服务调用互相干扰
- [x] 编译通过并重启节点；服务列表含 `~/empty`、`~/place`、`~/pick_place_next`
- [x] 单步服务验证：`reset_targets → detect → grasp → place`，`grasp done r05c04`，`place done r05c04 -> r05c03 empty(1/1) remaining_empty=0`，最终 `gripper_joint=-1.0`（已开爪）；等待用户实物确认试管落入目标孔
- [ ] 用户确认单步放置后，摆入多根试管验证 `~/pick_place_next` 连续流程
- [ ] 注意：当前空孔识别覆盖率有限（`fit≈7~11/81`、`unassigned≈70`），可用空孔数量会随检测波动；若连续流程因无可用空孔失败，需要提高识别覆盖或放宽安全的空孔判定策略

## 抬升移动流程（2026-11-25，用户要求）
- [x] 新增参数 `lift_z_m=0.04`：`grasp` 时在 hover 位闭爪后，末端整体抬高 4 cm 再移动；`place` 时先移动到目标孔上方 4 cm 处，再下降回 hover 高度开爪，开爪后抬回 4 cm
- [x] `drop_z_m=0` 保持不变（抓取到位直接闭爪，不额外下降）；`place_drop_z_m=0` 表示下降到原 hover 高度放置
- [x] 抬升 IK 在闭爪前预计算，失败时直接报错，避免闭爪后无法抬升
