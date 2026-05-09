#!/usr/bin/env python3
"""MoveIt2 双臂测试 - 使用 pymoveit2 控制左臂"""
import rclpy
from rclpy.node import Node
from pymoveit2 import MoveIt2
from pymoveit2 import GripperInterface
import math

def main():
    rclpy.init()
    node = Node("moveit2_test")

    # 创建 MoveIt2 实例 - 左臂
    moveit2 = MoveIt2(
        node=node,
        gripper="",
        group_name="jaka_kargo_arm_l",
        base_frame_name="base_link"
    )

    # 获取当前关节位置
    node.get_logger().info("读取当前关节位置...")
    current_joints = moveit2.get_current_joint_state()
    node.get_logger().info(f"当前关节: {current_joints}")

    # 设置目标关节角度 (弧度)
    target_joints = list(current_joints)
    # 简单测试：第1个关节移动 +0.5 rad
    if len(target_joints) >= 7:
        target_joints[0] += 0.3

    node.get_logger().info(f"目标关节: {target_joints}")

    # 移动到目标
    node.get_logger().info("开始移动...")
    moveit2.move_to_joint_value_target(
        joint_values=target_joints,
        max_velocity_scaling_factor=0.1,
        max_acceleration_scaling_factor=0.1
    )
    moveit2.wait_until_executed()

    node.get_logger().info("移动完成!")
    rclpy.shutdown()

if __name__ == "__main__":
    main()
