# KARGO_Bimanual 项目文档

> 更新时间：2026-04-20

---

## 一、项目概述

KARGO_Bimanual 双臂开发平台，基于 JAKA SDK 2.3.0 (DUAL)，实现双臂协同控制 + 视觉引导抓取。

**开发者**：赵四维、朱骏晖（上海交通大学）

---

## 二、目录结构

```
jaka_ws/
├── KARGO_Bimanual/              # 主项目目录
│   ├── vision_grasp.cpp          # 视觉抓取主程序（四阶段流程）
│   ├── vision_grasp_ros2.cpp     # ROS2版视觉抓取（带碰撞检测）
│   ├── SJTU-CARGO.h              # 工具函数库
│   ├── CMakeLists.txt            # 编译配置
│   │
│   ├── src/                      # 核心模块
│   │   ├── control/              # 控制模块
│   │   │   ├── edg_interface.hpp # EDG高速数据接口
│   │   │   └── force_controller.hpp # 导纳力控
│   │   ├── planning/            # 规划模块
│   │   │   ├── motion_planner.hpp # 四阶段运动规划器
│   │   │   └── speed_adaptive.hpp # 速度自适应
│   │   ├── vision/               # 视觉模块
│   │   │   ├── handeye_transform.hpp # 手眼坐标变换
│   │   │   └── vision_module.hpp # 视觉感知抽象
│   │   └── utils/
│   │       └── robot_utils.hpp   # 工具函数
│   │
│   ├── lib/                      # SDK动态库
│   │   └── libjakaAPI_2_3_0_DUAL_7.so
│   │
│   ├── description/              # URDF + meshes
│   │   └── jaka_kargo_description/
│   │
│   ├── tools/                    # 测试脚本
│   │   └── test_arm.py           # MoveIt2 双臂测试
│   │
│   ├── orbbec_ros2_ws/           # ROS2 工作空间
│   │   └── src/
│   │       ├── vision_detector/  # 视觉检测节点
│   │       └── jaka_kargo_moveit_config/ # MoveIt2 配置
│   │
│   └── external/                 # 官方参考包（只读）
│       ├── jaka_kargo_driver/    # 官方 SDK 封装（K1）
│       ├── jaka_kargo_msgs/      # 官方消息定义
│       ├── jaka_kargo_planner/    # MoveIt 规划服务器
│       └── jaka_kargo_moveit_config/ # 官方 MoveIt2 配置
│
└── jaka_file/                    # SDK文档、标定文档
```

---

## 三、编译

### 3.1 主程序（vision_grasp）

```bash
cd ~/jaka_ws/KARGO_Bimanual/build
cmake ..
make vision_grasp
```

### 3.2 ROS2 视觉节点

```bash
cd ~/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select vision_detector
```

### 3.3 MoveIt2 配置

```bash
cd ~/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select jaka_kargo_description jaka_kargo_moveit_config
```

---

## 四、运行

### 4.1 vision_grasp（真实机器人）

```bash
cd ~/jaka_ws/KARGO_Bimanual/build
./vision_grasp <robot_ip> <local_ip> [x] [y] [z]

# 示例（命令行参数作为模拟目标位置）
./vision_grasp 10.5.5.100 10.5.5.200 200 0 400
```

**程序流程（四阶段）：**

```
阶段 0: 视觉检测
  └─ SimulatedPoseEstimator 给出目标 (x=200, y=0, z=400) mm（相机坐标系）
  └─ HandEyeTransform 变换到 基坐标系

阶段 1: APPROACH（高速接近）
  └─ 运动到目标上方 80mm 处
  └─ 速度：60mm/s（距离>150mm时）
  └─ 方式：左臂 PTP 运动，右臂保持初始位置

阶段 2: INSERT（低速接近）
  └─ 运动到目标位置
  └─ 速度：5mm/s（距离<50mm时）
  └─ 安全检查：距离>500mm 跳过（IK解可能异常）

阶段 3: FORCE_CONTROL（导纳力控插入）
  └─ 进入导纳力控模式
  └─ 末端顺应外力，精密插入

阶段 4: RETRACT（撤回）
  └─ Z轴上移 100mm
```

### 4.2 MoveIt2 RViz 仿真（不需要真实机器人）

```bash
cd ~/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true
```

操作方法：
1. Planning Group 选 `jaka_kargo_arm_l` 或 `jaka_kargo_arm_r`
2. 拖动橙色交互球到目标位置
3. 点击 **Plan** → **Execute**

### 4.3 ROS2 视觉检测节点

**启动相机**（需要 Orbbec Gemini 330）：
```bash
cd ~/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch orbbec_camera gemini_330_series.launch.py
```

**启动视觉检测**：
```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 run vision_detector vision_detector_node
```

---

## 五、核心模块说明

### 5.1 vision_grasp.cpp 主流程

**目标位置来源**：`SimulatedPoseEstimator`（模拟视觉）
- 默认目标：传入参数 x=200, y=0, z=400（毫米，相机坐标系）
- 真实相机替换：`ArucoPoseEstimator` 或 `GeometricPoseEstimator`

**坐标变换**：
```
T_base_obj = T_base_gripper × T_gripper_cam × T_cam_obj
```
手眼标定参数在 `configs/cam0_handeye_result.json`

**运动控制**：
- 底层调用 `robot.multi_mov_with_ext()` → SDK 内部 PTP 轨迹
- `single_arm_move()` 执行单臂运动并等待到位
- `SpeedAdaptive` 根据距离动态调整速度

### 5.2 EDGInterface（src/control/edg_interface.hpp）

高速数据接口，500Hz+ 实时读取机器人状态。

```cpp
EDGInterface edg(robot);
edg.init(true, "10.5.5.200");
edg.get_state(0, &joint, &pose);       // 获取左臂状态
edg.edg_servo_j(0, target_joint, ABS); // 关节空间伺服
```

### 5.3 ForceController（src/control/force_controller.hpp）

导纳力控封装。进入后机器人顺应外力，可用于精密插入。

```cpp
force_ctrl.enter_force_control(
    10.0, 5.0, 2.0,    // ftUser, ftConstant, ftRebound
    20.0, 20.0, 30.0,  // max_fx, max_fy, max_fz
    5.0, 5.0, 5.0      // max_tx, ty, tz
);
// ... 运动 ...
force_ctrl.exit_force_control();
```

### 5.4 MotionPlanner（src/planning/motion_planner.hpp）

四阶段运动规划器。

```cpp
MotionPlanner planner(robot, handeye);
auto plan = planner.plan_approach(target_pose, current_joint, 80.0, LINEAR_MOVE);
planner.execute_plan(plan);
```

### 5.5 MoveIt2（orbbec_ros2_ws/src/jaka_kargo_moveit_config/）

官方 MoveIt2 配置，已迁移到项目。

- 运动组：`jaka_kargo_arm_l`, `jaka_kargo_arm_r`, `jaka_kargo_body`, `jaka_kargo_full_robot`
- 规划器：CHOMP, OMPL, Pilz Industrial Motion Planner (PTP/LIN/CIRC)
- 碰撞检测：SRDF 中的 disable_collisions 列表

---

## 六、运动函数位置

| 函数 | 文件 | 说明 |
|------|------|------|
| `single_arm_move()` | `vision_grasp.cpp:~360` | 单臂运动 + 到位等待 |
| `dual_arm_ext_move()` | `vision_grasp.cpp:~300` | 双臂+外部轴组合运动 |
| `ext_axis_move()` | `vision_grasp.cpp:~380` | 外部轴单独运动 |
| `kargo_init_pose()` | `SJTU-CARGO.h:102` | 双臂同时复位 |
| `checkCollision()` | `vision_grasp_ros2.cpp:~280` | 双臂碰撞检测 |
| `checkSelfCollision()` | `vision_grasp_ros2.cpp:~295` | 关节自碰撞检测 |

---

## 七、当前状态

### 已完成
- ✅ 目录整理（KARGO_Bimanual）
- ✅ MoveIt2 配置迁移（RViz 仿真可跑）
- ✅ vision_grasp.cpp APPROACH→INSERT 修复
- ✅ 双臂规划组配置（arm_l/arm_r/body/full_robot）
- ✅ 官方 SRDF 碰撞检测参数复制
- ✅ vision_detector 编译

### 待解决
- ⏳ Orbbec 相机驱动（`ros2_control_node` 依赖问题，需要 sudo）
- ⏳ 真实机器人运动测试
- ⏳ 相机标定参数加载
- ⏳ MoveIt2 与真实机器人控制器对接
- ⏳ 双臂 + 外部轴（升降柱）协同运动

---

## 八、待解决问题

### 8.1 避障
- [ ] JAKA SDK 内置碰撞检测（需确认是否支持）
- [ ] 双臂互斥区域检测（`checkCollision()` 已实现）
- [x] MoveIt2 集成（RRT 避障，RViz 仿真可用）
- [ ] 力控顺应（物理避障，已集成）

### 8.2 双臂 + 升降柱协同
- [ ] `multi_mov_with_ext` 支持同时 3 单元（左右臂 + 外部轴）
- [ ] 圆弧插值：每步计算 IK，下发 `multi_mov_with_ext`
- [ ] 外部轴逆运动学（外部轴只有位置控制，无姿态）

### 8.3 VLA 集成
- [ ] VLA 作为 task planner（自然语言 → 目标位置）
- [ ] 传统控制负责精确执行 + 避障
- [ ] 当前架构预留 `VLAInterface` 扩展点

---

## 九、依赖

### 系统依赖
- ROS2 Humble
- OpenCV 4.5+
- CMake 3.7+
- GCC 7+
- MoveIt2 (`ros-humble-moveit`)
- pymoveit2 (`ros-humble-pymoveit2`)

### ROS2 包
- `rclcpp`, `std_msgs`, `sensor_msgs`, `geometry_msgs`
- `tf2_ros`, `image_transport`
- `moveit_ros_move_group`, `moveit_ros_planning_interface`
- `controller_manager`, `ros2_control`

### 安装命令
```bash
sudo apt-get install -y ros-humble-moveit
sudo apt-get install -y ros-humble-controller-manager ros-humble-ros2-control
sudo apt-get install -y ros-humble-pymoveit2
sudo apt-get install -y ros-humble-camera-info-manager
```

---

## 十、常用命令

```bash
# 编译主程序
cd ~/jaka_ws/KARGO_Bimanual/build && cmake .. && make vision_grasp

# 运行视觉抓取（真实机器人）
./vision_grasp 10.5.5.100 10.5.5.200 200 0 400

# MoveIt2 仿真
cd ~/jaka_ws/KARGO_Bimanual/orbbec_ros2_ws
source /opt/ros/humble/setup.bash && source install/local_setup.bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true

# 启动相机
ros2 launch orbbec_camera gemini_330_series.launch.py

# 启动视觉检测
ros2 run vision_detector vision_detector_node

# 查看检测结果
ros2 topic echo /vision/target_left

# 测试 MoveIt2 Python
/usr/bin/python3 ~/jaka_ws/KARGO_Bimanual/tools/test_arm.py
```
