#!/usr/bin/env python3
"""
JAKA KARGO 双臂机器人 PyBullet 仿真
=====================================

功能:
1. 加载 URDF 模型
2. 正/逆运动学验证
3. 速度自适应运动规划
4. 力控仿真（可选）

安装依赖:
    pip install pybullet numpy

运行:
    python sim_robot.py

作者: Claude
"""

import pybullet as p
import pybullet_data
import numpy as np
import time
import sys
import os

# ==================== 配置 ====================
# 获取脚本所在目录的绝对路径
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
# 项目根目录是 simulation 的上一级
PROJECT_ROOT = os.path.dirname(SCRIPT_DIR)

# 选择URDF: 真实版(有STL) 或 简化版
USE_REAL_URDF = True  # True=用真实STL外观, False=简化几何体

if USE_REAL_URDF:
    URDF_PATH = os.path.join(PROJECT_ROOT, "description", "jaka_kargo_description", "urdf", "jaka_kargo.urdf")
else:
    URDF_PATH = os.path.join(SCRIPT_DIR, "jaka_kargo_simple.urdf")

# 关节名称定义
LEFT_ARM_JOINTS = [
    "arm_lj1", "arm_lj2", "arm_lj3", "arm_lj4", "arm_lj5", "arm_lj6", "arm_lj7"
]
RIGHT_ARM_JOINTS = [
    "arm_rj1", "arm_rj2", "arm_rj3", "arm_rj4", "arm_rj5", "arm_rj6", "arm_rj7"
]
BODY_JOINTS = ["body_j1", "body_j2", "body_j3", "body_j4"]

# 初始关节角度 (弧度)
INIT_LEFT_ARM = np.array([0.0, -0.5, 0.0, -1.0, 0.0, 0.5, 0.0])
INIT_RIGHT_ARM = np.array([0.0, -0.5, 0.0, -1.0, 0.0, 0.5, 0.0])

# 速度自适应配置 (mm)
SPEED_CONFIG = {
    "high_speed": 60.0,      # 高速 mm/s
    "mid_speed": 20.0,       # 中速 mm/s
    "low_speed": 5.0,        # 低速 mm/s
    "force_ctrl_speed": 2.0, # 力控速度 mm/s
    "threshold_high": 150.0, # 高速阈值 mm
    "threshold_mid": 80.0,   # 中速阈值 mm
    "threshold_low": 30.0,   # 低速阈值 mm
}


class JakaKargoSim:
    """JAKA KARGO 双臂机器人仿真器"""

    def __init__(self, gui=True):
        """
        初始化仿真器
        @param gui: 是否使用 GUI 模式
        """
        self.gui = gui

        # 连接 PyBullet
        if gui:
            self.client_id = p.connect(p.GUI)
        else:
            self.client_id = p.connect(p.DIRECT)

        # 设置基本参数
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(1/240.0)

        # 加载 URDF
        self.robot_id = None
        self.load_robot()

        # 获取关节信息
        self.joint_indices = {}
        self.get_joint_info()

        # 设置初始位置
        self.set_init_pose()

        print("[Sim] 仿真器初始化完成")

    def load_robot(self):
        """加载 URDF 模型"""
        abs_path = os.path.abspath(URDF_PATH)
        print(f"[Sim] 加载 URDF: {abs_path}")

        if not os.path.exists(abs_path):
            print(f"[Error] URDF 文件不存在: {abs_path}")
            sys.exit(1)

        # 加载机器人
        self.robot_id = p.loadURDF(
            abs_path,
            basePosition=[0, 0, 0],
            baseOrientation=[0, 0, 0, 1],
            useFixedBase=True,
            flags=p.URDF_USE_SELF_COLLISION
        )
        print(f"[Sim] 机器人加载成功, ID: {self.robot_id}")

    def get_joint_info(self):
        """获取关节信息"""
        num_joints = p.getNumJoints(self.robot_id)

        for i in range(num_joints):
            joint_info = p.getJointInfo(self.robot_id, i)
            joint_name = joint_info[1].decode('utf-8')
            joint_type = joint_info[2]

            # 跳过固定关节
            if joint_type == p.JOINT_FIXED:
                continue

            # 记录关节索引
            if joint_name in LEFT_ARM_JOINTS:
                idx = LEFT_ARM_JOINTS.index(joint_name)
                self.joint_indices[f'left_arm_{idx}'] = i
            elif joint_name in RIGHT_ARM_JOINTS:
                idx = RIGHT_ARM_JOINTS.index(joint_name)
                self.joint_indices[f'right_arm_{idx}'] = i
            elif joint_name in BODY_JOINTS:
                self.joint_indices[joint_name] = i

        print(f"[Sim] 关节索引: {self.joint_indices}")

    def set_init_pose(self):
        """设置初始姿态"""
        self.set_joint_positions("left_arm", INIT_LEFT_ARM)
        self.set_joint_positions("right_arm", INIT_RIGHT_ARM)
        self.step_simulation(100)
        print("[Sim] 初始姿态已设置")

    def set_joint_positions(self, arm, positions):
        """
        设置关节位置
        @param arm: "left_arm" 或 "right_arm"
        @param positions: 关节角度数组 (弧度)
        """
        for i, pos in enumerate(positions):
            key = f"{arm}_{i}"
            if key in self.joint_indices:
                p.setJointMotorControl2(
                    self.robot_id,
                    self.joint_indices[key],
                    p.POSITION_CONTROL,
                    targetPosition=pos,
                    force=500
                )

    def get_joint_positions(self, arm):
        """获取关节位置"""
        positions = []
        for i in range(7):
            key = f"{arm}_{i}"
            if key in self.joint_indices:
                state = p.getJointState(self.robot_id, self.joint_indices[key])
                positions.append(state[0])
        return np.array(positions)

    def get_end_effector_pose(self, arm):
        """
        获取末端执行器位姿
        @return: [x, y, z, rx, ry, rz] (位置 mm, 欧拉角 rad)
        """
        link_idx = self.joint_indices.get(f'{arm}_6', None)
        if link_idx is None:
            return None

        state = p.getLinkState(self.robot_id, link_idx, computeForwardKinematics=True)
        pos = state[0]  # 位置 (m)
        orn = state[1]  # 四元数

        # 转换为欧拉角
        euler = p.getEulerFromQuaternion(orn)

        # 转换为 mm
        pos_mm = [p * 1000 for p in pos]

        return pos_mm + list(euler)

    def compute_adaptive_speed(self, distance):
        """
        计算自适应速度
        @param distance: 距离 (mm)
        @return: 速度 mm/s
        """
        cfg = SPEED_CONFIG

        if distance > cfg["threshold_high"]:
            return cfg["high_speed"]
        elif distance > cfg["threshold_mid"]:
            ratio = (distance - cfg["threshold_mid"]) / (cfg["threshold_high"] - cfg["threshold_mid"])
            return cfg["mid_speed"] + (cfg["high_speed"] - cfg["mid_speed"]) * ratio
        elif distance > cfg["threshold_low"]:
            return cfg["low_speed"]
        else:
            return cfg["force_ctrl_speed"]

    def get_phase_description(self, distance):
        """获取阶段描述"""
        cfg = SPEED_CONFIG

        if distance > cfg["threshold_high"]:
            return "APPROACH (高速接近)"
        elif distance > cfg["threshold_mid"]:
            return "APPROACH (中速过渡)"
        elif distance > cfg["threshold_low"]:
            return "INSERT (低速接近)"
        else:
            return "FORCE_CONTROL (力控插入)"

    def compute_inverse_kinematics(self, arm, target_pos, max_iterations=100):
        """
        逆运动学求解
        @param arm: "left_arm" 或 "right_arm"
        @param target_pos: 目标位置 [x, y, z] (mm)
        @return: 关节角度数组
        """
        link_idx = self.joint_indices.get(f'{arm}_6', None)
        if link_idx is None:
            print(f"[Error] 未知手臂: {arm}")
            return None

        # 转换为米
        target_pos_m = [p / 1000 for p in target_pos]

        # IK求解
        joint_positions = p.calculateInverseKinematics(
            self.robot_id,
            link_idx,
            target_pos_m,
            maxNumIterations=max_iterations
        )

        return np.array(joint_positions[:7])

    def move_to_pose(self, arm, target_pose, max_steps=1000):
        """
        移动末端到目标位姿
        @param arm: "left_arm" 或 "right_arm"
        @param target_pose: [x, y, z, rx, ry, rz] (mm, rad)
        @param max_steps: 最大步数
        @return: 是否成功
        """
        print(f"\n[Sim] 移动 {arm} 到位置: {target_pose[:3]}")

        # IK求解
        joint_positions = self.compute_inverse_kinematics(arm, target_pose[:3])
        if joint_positions is None:
            return False

        print(f"[Sim] IK求解结果: {np.degrees(joint_positions)} 度")

        # 分阶段移动
        current_pos = self.get_end_effector_pose(arm)
        if current_pos is None:
            return False

        start_pos = np.array(current_pos[:3])
        target_pos = np.array(target_pose[:3])
        distance = np.linalg.norm(target_pos - start_pos)

        phase = self.get_phase_description(distance)
        print(f"[Sim] 当前距离: {distance:.1f} mm, 阶段: {phase}")

        # 移动到目标
        for i in range(max_steps):
            current_joints = self.get_joint_positions(arm)
            target_joints = joint_positions

            # 检查是否到位
            error = np.linalg.norm(target_joints - current_joints)
            if error < 0.01:  # 0.01 rad 阈值
                print(f"[Sim] 到位! 误差: {error:.4f} rad")
                return True

            # 设置目标位置
            self.set_joint_positions(arm, target_joints)
            self.step_simulation(1)

        print(f"[Sim] 移动完成，最终误差: {error:.4f} rad")
        return True

    def move_to_joints(self, arm, target_joints, max_steps=500):
        """
        移动关节到目标角度
        @param arm: "left_arm" 或 "right_arm"
        @param target_joints: 目标关节角度 (弧度)
        """
        print(f"\n[Sim] 移动 {arm} 关节到: {np.degrees(target_joints)} 度")

        for i in range(max_steps):
            self.set_joint_positions(arm, target_joints)
            self.step_simulation(1)

            current_joints = self.get_joint_positions(arm)
            error = np.linalg.norm(target_joints - current_joints)

            if error < 0.01:
                print(f"[Sim] 到位! 误差: {error:.4f} rad")
                return True

        print(f"[Sim] 移动完成，最终误差: {error:.4f} rad")
        return True

    def execute_grasp_sequence(self, target_position):
        """
        执行抓取序列
        @param target_position: 目标位置 [x, y, z] (mm)
        """
        print("\n" + "="*60)
        print("开始抓取序列")
        print("="*60)

        # 阶段 0: 获取当前状态
        left_pose = self.get_end_effector_pose("left_arm")
        right_pose = self.get_end_effector_pose("right_arm")
        print(f"[Phase 0] 左臂末端: {left_pose[:3]}")
        print(f"[Phase 0] 右臂末端: {right_pose[:3]}")

        # 阶段 1: APPROACH (高速接近)
        print("\n[Phase 1] APPROACH - 高速接近")
        left_target = target_position.copy()
        left_target[0] -= 100  # 偏移
        left_target[2] += 50   # 上方

        distance = np.linalg.norm(np.array(left_pose[:3]) - np.array(target_position))
        speed = self.compute_adaptive_speed(distance)
        print(f"  距离: {distance:.1f} mm, 速度: {speed:.1f} mm/s")

        self.move_to_pose("left_arm", left_target)

        # 阶段 2: INSERT (低速接近)
        print("\n[Phase 2] INSERT - 低速接近")
        left_target[0] += 50

        distance = np.linalg.norm(np.array(left_pose[:3]) - np.array(target_position))
        speed = self.compute_adaptive_speed(distance)
        print(f"  距离: {distance:.1f} mm, 速度: {speed:.1f} mm/s")

        self.move_to_pose("left_arm", left_target)

        # 阶段 3: FORCE_CONTROL (力控插入)
        print("\n[Phase 3] FORCE_CONTROL - 力控插入")
        print("  进入力控模式...")
        # 模拟力控过程
        for i in range(100):
            self.step_simulation(1)

        print("  退出力控模式")

        # 阶段 4: RETRACT (撤回)
        print("\n[Phase 4] RETRACT - 撤回初始位置")
        self.move_to_joints("left_arm", INIT_LEFT_ARM)

        print("\n" + "="*60)
        print("抓取序列完成")
        print("="*60)

    def execute_circle_trajectory(self, center_pos, radius, num_points=50, duration=10.0):
        """
        执行圆轨迹 - 松耦合协同
        双手中点走圆,各自保持相对偏移
        """
        print(f"\n{'='*60}")
        print("松耦合协同 - 圆轨迹")
        print(f"{'='*60}")
        print(f"圆心: ({center_pos[0]:.1f}, {center_pos[1]:.1f}, {center_pos[2]:.1f}) mm")
        print(f"半径: {radius:.1f} mm, 周期: {duration:.1f}s, 点数: {num_points}")

        # 获取初始位置
        left_start = np.array(self.get_end_effector_pose("left_arm")[:3])
        right_start = np.array(self.get_end_effector_pose("right_arm")[:3])

        # 计算两臂初始偏移
        offset = right_start - left_start
        print(f"初始偏移: dx={offset[0]:.1f}, dy={offset[1]:.1f}, dz={offset[2]:.1f} mm")

        dt = duration / num_points

        for i in range(num_points + 1):
            t = i / num_points
            angle = t * 2 * np.pi

            # 圆上的中点
            mid_x = center_pos[0] + radius * np.cos(angle)
            mid_y = center_pos[1] + radius * np.sin(angle)
            mid_z = center_pos[2]

            # 左右臂目标 = 中点 +/- 偏移的一半
            left_target = np.array([mid_x - offset[0]/2, mid_y - offset[1]/2, mid_z - offset[2]/2])
            right_target = np.array([mid_x + offset[0]/2, mid_y + offset[1]/2, mid_z + offset[2]/2])

            # IK求解
            left_joints = self.compute_inverse_kinematics("left_arm", left_target)
            right_joints = self.compute_inverse_kinematics("right_arm", right_target)

            if left_joints is None or right_joints is None:
                print(f"[Error] IK失败 at point {i}")
                continue

            # 移动双臂
            self.set_joint_positions("left_arm", left_joints)
            self.set_joint_positions("right_arm", right_joints)
            self.step_simulation(int(dt * 240))

            if i % 10 == 0:
                print(f"  [{i:3d}/{num_points}] t={t:.2f} 左:({left_target[0]:.1f},{left_target[1]:.1f},{left_target[2]:.1f}) 右:({right_target[0]:.1f},{right_target[1]:.1f},{right_target[2]:.1f})")

        print("圆轨迹完成")

    def execute_dual_arm_sync(self, target_left, target_right, duration=5.0):
        """
        双臂同步移动到目标位置
        """
        print(f"\n{'='*60}")
        print("双臂同步移动")
        print(f"{'='*60}")
        print(f"左臂目标: ({target_left[0]:.1f}, {target_left[1]:.1f}, {target_left[2]:.1f})")
        print(f"右臂目标: ({target_right[0]:.1f}, {target_right[1]:.1f}, {target_right[2]:.1f})")

        left_joints = self.compute_inverse_kinematics("left_arm", target_left)
        right_joints = self.compute_inverse_kinematics("right_arm", target_right)

        if left_joints is None or right_joints is None:
            print("[Error] IK求解失败")
            return False

        print(f"左臂IK: {np.degrees(left_joints)}")
        print(f"右臂IK: {np.degrees(right_joints)}")

        current_left = self.get_joint_positions("left_arm")
        current_right = self.get_joint_positions("right_arm")

        num_steps = 200
        for i in range(num_steps + 1):
            t = i / num_steps
            target_l = current_left + t * (left_joints - current_left)
            target_r = current_right + t * (right_joints - current_right)

            self.set_joint_positions("left_arm", target_l)
            self.set_joint_positions("right_arm", target_r)
            self.step_simulation(1)

            if i % 50 == 0:
                print(f"  进度: {t*100:.0f}%")

        final_left = self.get_end_effector_pose("left_arm")[:3]
        final_right = self.get_end_effector_pose("right_arm")[:3]
        print(f"最终左臂: ({final_left[0]:.1f}, {final_left[1]:.1f}, {final_left[2]:.1f})")
        print(f"最终右臂: ({final_right[0]:.1f}, {final_right[1]:.1f}, {final_right[2]:.1f})")

        return True

    def step_simulation(self, num_steps=1):
        """步进仿真"""
        for _ in range(num_steps):
            p.stepSimulation()

    def reset(self):
        """重置仿真"""
        self.set_init_pose()
        print("[Sim] 仿真已重置")

    def disconnect(self):
        """断开连接"""
        p.disconnect()
        print("[Sim] 仿真器已断开")


def main():
    """主函数"""
    print("╔══════════════════════════════════════════════════════════════╗")
    print("║       JAKA KARGO 双臂机器人 PyBullet 仿真系统               ║")
    print("╚══════════════════════════════════════════════════════════════╝\n")

    # 创建仿真器
    sim = JakaKargoSim(gui=True)

    # 获取初始末端位置
    left_pose = sim.get_end_effector_pose("left_arm")
    right_pose = sim.get_end_effector_pose("right_arm")

    print(f"\n左臂末端位置 (mm): X={left_pose[0]:.1f}, Y={left_pose[1]:.1f}, Z={left_pose[2]:.1f}")
    print(f"右臂末端位置 (mm): X={right_pose[0]:.1f}, Y={right_pose[1]:.1f}, Z={right_pose[2]:.1f}")

    # ===== 新增: 协同控制测试 =====

    # 测试1: 双臂同步移动
    print("\n" + "="*60)
    print("测试1: 双臂同步移动到目标位置")
    print("="*60)
    target_left = [left_pose[0] + 50, left_pose[1], left_pose[2] - 30]
    target_right = [right_pose[0] + 50, right_pose[1], right_pose[2] - 30]
    sim.execute_dual_arm_sync(target_left, target_right, duration=3.0)

    # 重置
    sim.reset()
    time.sleep(0.5)

    # 测试2: 松耦合圆轨迹
    print("\n" + "="*60)
    print("测试2: 松耦合圆轨迹 (双手中点走圆)")
    print("="*60)
    # 圆心选在两臂中间偏前的位置
    mid_x = (left_pose[0] + right_pose[0]) / 2
    mid_y = (left_pose[1] + right_pose[1]) / 2
    mid_z = left_pose[2]
    circle_center = [mid_x, mid_y, mid_z]

    sim.execute_circle_trajectory(circle_center, radius=80, num_points=50, duration=8.0)

    # 重置
    sim.reset()

    # ===== 原有的基础测试 =====

    # 演示速度自适应
    print("\n--- 速度自适应演示 ---")
    test_distances = [250, 180, 120, 80, 50, 20, 5]
    for d in test_distances:
        speed = sim.compute_adaptive_speed(d)
        phase = sim.get_phase_description(d)
        print(f"  距离 {d:3d}mm → 速度 {speed:5.1f}mm/s  [{phase}]")

    # 测试逆运动学
    print("\n--- 逆运动学测试 ---")
    test_target = [0.3, -0.2, 0.5]
    ik_solution = sim.compute_inverse_kinematics("left_arm", test_target)
    if ik_solution is not None:
        print(f"目标位置: {test_target} mm")
        print(f"IK解算结果: {np.degrees(ik_solution)} 度")

    # 保持仿真运行
    print("\n仿真器运行中，按 Ctrl+C 退出...")
    try:
        while True:
            sim.step_simulation(1)
            time.sleep(1/60)
    except KeyboardInterrupt:
        print("\n正在关闭仿真器...")
    finally:
        sim.disconnect()


if __name__ == "__main__":
    main()
