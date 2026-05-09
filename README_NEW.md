# KARGO_Bimanual 工作总结

> 更新时间：2026-04-20

---

## 一、项目概述

KARGO_Bimanual 双臂开发平台，基于 JAKA SDK 2.3.0 (DUAL)，实现双臂协同控制 + 视觉引导抓取。

**开发者**：赵四维、朱骏晖（上海交通大学）

**主要功能**：
- 双臂协同运动（左右臂 + 升降柱）
- 四阶段视觉引导抓取流程
- MoveIt2 运动规划（RViz 仿真）
- 导纳力控精密插入

---

## 二、目录结构

```
jaka_ws/
├── KARGO_Bimanual/              # 主项目目录
│   ├── vision_grasp.cpp          # 视觉抓取主程序
│   ├── vision_grasp_ros2.cpp     # ROS2版（带碰撞检测）
│   ├── SJTU-CARGO.h              # 工具函数库
│   ├── CMakeLists.txt
│   │
│   ├── src/                     # 核心模块
│   │   ├── control/             # EDG接口、力控
│   │   ├── planning/             # 运动规划
│   │   ├── vision/               # 手眼标定、视觉抽象
│   │   └── utils/               # 工具函数
│   │
│   ├── lib/                     # SDK: libjakaAPI_2_3_0_DUAL_7.so
│   │
│   ├── description/             # URDF + STL meshes
│   │
│   ├── configs/                 # 手眼标定参数
│   │
│   ├── tools/                   # 测试脚本
│   │   ├── test_arm.py          # MoveIt2 Python测试（pymoveit2）
│   │   └── test_moveit2.py      # MoveIt2 另一版本测试
│   │
│   ├── orbbec_ros2_ws/          # ROS2 工作空间
│   │   └── src/
│   │       ├── vision_detector/  # 视觉检测节点（YOLO）
│   │       └── jaka_kargo_moveit_config/ # MoveIt2 配置
│   │
│   └── external/                # 官方参考包（只读）
│       ├── jaka_kargo_driver/    # 官方 SDK 驱动（K1）
│       ├── jaka_kargo_msgs/      # 官方消息定义
│       ├── jaka_kargo_planner/   # MoveIt 规划服务器
│       ├── jaka_kargo_moveit_config/ # 官方 MoveIt2 配置
│       └── jaka_kargo_isaacsim/  # IsaacSim 仿真配置
│
└── jaka_file/                    # SDK文档、标定文档
```

---

## 三、已实现功能

### 3.1 vision_grasp.cpp 主程序

**四阶段流程**：

```
阶段 0: 视觉检测
  └─ SimulatedPoseEstimator 模拟检测（默认）
  └─ ArucoPoseEstimator 真实ArUco检测（--camera模式）
  └─ GraspDetector YOLO+深度图（--yolo模式）
  └─ HandEyeTransform 坐标变换（cam → base）
  └─ --base 模式跳过手眼变换

阶段 1: APPROACH（高速接近）
  └─ 运动到目标上方 80mm
  └─ 速度：60mm/s（距离>150mm）
  └─ single_arm_move 控制左臂，右臂保持初始姿态

阶段 2: INSERT（低速接近）
  └─ 运动到目标位置
  └─ 速度：5mm/s（距离<50mm）
  └─ 安全检查：距离>500mm 跳过（IK解异常保护）

阶段 3: FORCE_CONTROL（导纳力控）
  └─ 进入导纳力控模式
  └─ 末端顺应外力，精密插入

阶段 4: RETRACT（撤回）
  └─ 撤回初始位置（双臂 + 升降柱）
```

**运动函数**：
- `dual_arm_ext_move()` — 双臂+升降柱同时运动（PTP），等待双臂到位
- `single_arm_move()` — 单臂运动（APPROACH/INSERT 阶段）
- `ext_axis_move()` — 外部轴单独运动

**程序流程**：
1. 登录机器人 → 2. 初始化EDG → 3. 上电 → 4. 使能机械臂 → 5. 使能外部轴
2. 移动到初始位置（双臂呈祈祷姿势 + 升降柱400mm）→ **停顿3秒**
3. 启动数据采集线程（50ms采样）→ 4. 主流程循环

### 3.2 MoveIt2 配置

已迁移到 `orbbec_ros2_ws/src/jaka_kargo_moveit_config/`

**运动组**：
- `jaka_kargo_arm_l` — 左臂 7 关节
- `jaka_kargo_arm_r` — 右臂 7 关节
- `jaka_kargo_body` — 升降柱 4 关节
- `jaka_kargo_full_robot` — 全体

**规划器**：
- CHOMP（平滑轨迹）
- OMPL（RRT/RRT* 避障）
- Pilz Industrial Motion Planner（PTP/LIN/CIRC 直线插补）

**RViz 仿真**：
```bash
cd ~/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash && source install/local_setup.bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true
```

### 3.3 视觉检测节点

位置：`orbbec_ros2_ws/src/vision_detector/`

**功能**：
- YOLO 目标检测（支持模拟模式）
- 深度图 → 3D 位置
- 发布 `/vision/target_left`、`/vision/target_right`

**话题**：
- 订阅：`/camera/color/image_raw`、`/camera/depth/image_raw`
- 发布：`/vision/target_left`（PoseArray）

### 3.4 核心模块

| 模块 | 文件 | 功能 |
|------|------|------|
| EDGInterface | `src/control/edg_interface.hpp` | 500Hz 高速状态读取、伺服控制 |
| ForceController | `src/control/force_controller.hpp` | 导纳力控封装 |
| MotionPlanner | `src/planning/motion_planner.hpp` | 四阶段运动规划 |
| SpeedAdaptive | `src/planning/speed_adaptive.hpp` | 速度自适应 |
| HandEyeTransform | `src/vision/handeye_transform.hpp` | 手眼坐标变换 |
| VisionModule | `src/vision/vision_module.hpp` | 视觉抽象（Simulated/YOLO/ArUco/GraspDetector） |

---

## 四、2026-04-20 修复的问题

### Bug 1: 右臂第7关节未发送（已修复）

**问题**：`dual_arm_ext_move` 中用 `for (int i = 0; i < 6` 循环复制关节角，但 JAKA 双臂是 7 关节机器人，导致第7关节始终未发送命令。

**修复位置**：`vision_grasp.cpp:158, 172, 223, 225`

**修复内容**：
```cpp
// 修复前：for (int i = 0; i < 6; ++i)
// 修复后：for (int i = 0; i < 7; ++i)
```

**现象**：右臂第7关节不动，到位检测第7关节不检查。

### Bug 2: APPROACH 到位后位置错误（INSERT 跳过）

**问题**：目标 (0, 0, 100) mm 经手眼变换后得到 (742, 488, -132) mm，距离当前实际位置约 596mm，超过 500mm 阈值导致 INSERT 阶段跳过。

**根本原因**：`configs/cam0_handeye_result.json` 手眼标定参数不正确。

**现象**：
```
检测到目标 (相机下): X=0 Y=0 Z=100 mm
目标在基坐标系下: X=742.205 Y=488.233 Z=-132.492 mm  ← 数值不合理
当前到目标距离: 596.699 mm
INSERT 目标距离过大 (596.699 mm)，可能是 IK 解异常，跳过运动
```

### Bug 3: 手眼标定参数错误（待解决）

**文件**：`configs/cam0_handeye_result.json`

**问题**：标定类型为 eye_in_hand，但变换链使用错误，导致相机到基座的变换结果完全错误。

**当前变换链**：
```
T_base_obj = T_base_gripper × T_gripper_cam × T_cam_obj
```

**可能问题**：
1. T_gripper_cam 的旋转轴朝向可能需要验证
2. 单位转换（米→毫米）可能有误差
3. gripper_frame_name=head_ud 与实际末端执行器不匹配

---

## 五、当前状态

### 已完成

- ✅ 目录整理（KARGO_Bimanual）
- ✅ 双臂 + 升降柱协同运动（`dual_arm_ext_move`）
- ✅ 四阶段视觉引导抓取流程
- ✅ APPROACH→INSERT 序列修复（更新实际到位位置）
- ✅ 导纳力控 FORCE_CONTROL
- ✅ MoveIt2 配置迁移（RViz 仿真可用）
- ✅ 运动组配置（arm_l / arm_r / body / full_robot）
- ✅ vision_detector ROS2 节点编译
- ✅ 官方 SRDF 碰撞检测参数
- ✅ 初始位置增加 3 秒停顿
- ✅ 右臂第7关节 bug 修复（`i < 7`）
- ✅ `dual_arm_ext_move` 到位检测覆盖全部 7 关节
- ✅ `ArucoPoseEstimator` 实现（OpenCV ArUco）
- ✅ CMakeLists.txt 加入 OpenCV 4 依赖
- ✅ `--base` 跳过手眼变换模式
- ✅ `--camera` 真实相机 + ArUco 检测模式
- ✅ `--yolo --target-class` YOLO 检测 + 深度图模式
- ✅ `--detect-only` 不连机器人只测检测模式
- ✅ `--junior-6d` 师弟6D位姿接口占位

### 待解决

- ⏳ 手眼标定参数错误（目标位置计算偏差大）— **等师弟6D位姿**
- ⏳ Orbbec 相机 V4L2 访问（ROS2不通时是否能用）
- ⏳ 右臂实际轨迹验证（需添加详细关节角度日志）
- ⏳ MoveIt2 与真实机器人控制器对接（需要 jaka_kargo_driver）
- ⏳ 直线插补（LIN）替代当前 PTP
- ⏳ 避障（RRT* 真实机器人）
- ⏳ 师弟：实现6D位姿估计算法（接口已留好）
- ⏳ 师弟：提供真实深度图数据（YOLO+深度图现在用的是模拟深度）

---

## 六、已知问题

### 6.1 目标位置计算错误（核心问题）

```
检测到目标 (相机下): X=0 Y=0 Z=100 mm
目标在基坐标系下: X=742.205 Y=488.233 Z=-132.492 mm  ← Z为负数，完全不合理
当前到目标距离: 596.699 mm
INSERT 目标距离过大，跳过运动
```

**原因**：`configs/cam0_handeye_result.json` 手眼标定参数不正确。

**修复方案**：
1. 重新进行手眼标定
2. 或跳过变换，用基坐标系目标直接测试

### 6.2 到位判断阈值

当前使用阈值 0.15 rad（~8.6°），对于精细操作可能过于宽松。

---

## 七、运行命令

### 7.1 真实机器人抓取程序

```bash
export LD_LIBRARY_PATH=$HOME/jaka_ws/KARGO_Bimanual/lib:$LD_LIBRARY_PATH
cd $HOME/jaka_ws/KARGO_Bimanual/build
./vision_grasp <robot_ip> <local_ip> [x] [y] [z]

# 模拟视觉（默认）
./vision_grasp 10.5.5.100 10.5.5.200 0 0 100

# 使用真实相机 + ArUco 检测
./vision_grasp 10.5.5.100 10.5.5.200 --camera --aruco-id 0

# 使用 YOLO 检测 + 深度图（检测 bottle）
./vision_grasp 10.5.5.100 10.5.5.200 --yolo --target-class bottle

# 使用 YOLO 检测指定类别（常用：COCO 80类）
# person, bicycle, car, bottle, cup, apple, orange, chair, laptop, phone ...
./vision_grasp 10.5.5.100 10.5.5.200 --yolo --target-class cup

# 跳过手眼变换，直接用基坐标系目标（用于测试臂运动）
./vision_grasp 10.5.5.100 10.5.5.200 400 0 300 --base

# 指定相机设备号
./vision_grasp 10.5.5.100 10.5.5.200 --camera --cam-device 1

# ===== 新增：只测检测，不连机器人 =====
# 不需要IP，不连机器人，直接打开相机测试YOLO检测
./vision_grasp --detect-only --yolo --target-class bottle
./vision_grasp --detect-only --yolo --target-class cup --cam-device 0

# ===== 新增：师弟6D位姿接口 =====
# 等师弟实现后替换
./vision_grasp 10.5.5.100 10.5.5.200 --junior-6d
```

### 师弟接口说明（--junior-6d）

师弟实现6D位姿估计算法后，需要：

1. 在 `vision_grasp.cpp` 中找到 `use_junior_6d` 分支（约第587行）
2. 替换占位代码为实际调用

**需要提供的输出格式**：
```cpp
CartesianPose estimate();  // 返回目标在相机坐标系下的6D位姿
// tran: x, y, z (mm)
// rpy:  rx, ry, rz (rad)
```

**坐标系**：相机坐标系（和 HandEyeTransform 的输入一致）

**文件位置**：`vision_grasp.cpp` 第587行附近

---

### 7.2 MoveIt2 RViz 仿真

```bash
cd $HOME/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash && source install/local_setup.bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true
```

### 7.3 编译

```bash
# 主程序
cd $HOME/jaka_ws/KARGO_Bimanual/build
rm -rf * && cmake .. && make vision_grasp

# ROS2 包
cd $HOME/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select vision_detector jaka_kargo_description jaka_kargo_moveit_config
```

---

## 八、下一步工作建议

### 优先级高

1. **修复手眼标定** — 重新标定或验证 `configs/cam0_handeye_result.json` 参数
2. **验证双臂实际轨迹** — 添加关节角度详细日志，确认右臂运动符合预期
3. **安装相机驱动依赖** — `sudo apt-get install ros-humble-backward-ros`
4. **真实相机测试** — 启动 Orbbec 驱动 + vision_detector

### 优先级中

5. **直线插补** — 用 MoveIt2 的 LIN 规划器替代当前 PTP
6. **避障集成** — 让 MoveIt2 的 RRT* 在真实机器人上生效
7. **升降柱 IK** — 外部轴只有位置控制，需确认逆运动学接口

### 优先级低

8. **VLA 集成** — 自然语言任务规划
9. **碰撞检测可视化** — 在 RViz 里显示碰撞对
10. **力控参数调试** — 根据实际插入阻力调整导纳参数

---

## 九、依赖安装

```bash
# 系统包（需 sudo）
sudo apt-get install -y ros-humble-moveit
sudo apt-get install -y ros-humble-controller-manager ros-humble-ros2-control
sudo apt-get install -y ros-humble-pymoveit2
sudo apt-get install -y ros-humble-camera-info-manager
sudo apt-get install -y ros-humble-backward-ros
```

---

## 十、重要参数

| 参数 | 值 | 位置 |
|------|-----|------|
| 升降柱初始高度 | 400 mm | `vision_grasp.cpp:437` |
| APPROACH 高度偏移 | +80 mm | `vision_grasp.cpp:505` |
| 高速阈值 | >150 mm → 60mm/s | `speed_adaptive.hpp` |
| 低速阈值 | <50 mm → 5mm/s | `speed_adaptive.hpp` |
| IK 异常跳过阈值 | >500 mm | `vision_grasp.cpp:550` |
| 到位判断阈值 | 0.15 rad | `vision_grasp.cpp:204` |
| 数据采样周期 | 50 ms | `vision_grasp.cpp:455` |
| 初始位置停顿时间 | 3 秒 | `vision_grasp.cpp:449` |

---

## 十一、通讯录

| 用途 | IP / 地址 |
|------|----------|
| 机器人控制器 | 10.5.5.100 |
| 本地网卡 | 10.5.5.200 |
| Orbbec 相机 | USB 2bc5:0673 |

---

## 十二、关键代码位置

| 功能 | 文件:行号 |
|------|----------|
| 初始位置关节角 | `vision_grasp.cpp:421-434` |
| 初始位置停顿3秒 | `vision_grasp.cpp:448-450` |
| dual_arm_ext_move 发送7关节 | `vision_grasp.cpp:158, 172` |
| dual_arm_ext_move 检测7关节 | `vision_grasp.cpp:223-225` |
| APPROACH 运动 | `vision_grasp.cpp:521-523` |
| APPROACH 到位后状态更新 | `vision_grasp.cpp:526-536` |
| INSERT 安全检查（500mm） | `vision_grasp.cpp:550-553` |
| 手眼变换调用 | `vision_grasp.cpp:489` |
| T_gripper_cam 硬编码值 | `handeye_transform.hpp:94-97` |
