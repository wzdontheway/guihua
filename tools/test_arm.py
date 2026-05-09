#!/usr/bin/env python3
"""MoveIt2 双臂测试 - 控制左臂关节运动"""
import time
import rclpy
from rclpy.node import Node
from pymoveit2 import MoveIt2

JOINT_NAMES = [
    "arm_lj1", "arm_lj2", "arm_lj3", "arm_lj4",
    "arm_lj5", "arm_lj6", "arm_lj7"
]

def main():
    rclpy.init()
    node = Node("moveit2_test")
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)

    moveit2 = MoveIt2(
        node=node,
        joint_names=JOINT_NAMES,
        base_link_name="base_link",
        end_effector_name="",
        group_name="jaka_kargo_arm_l",
        execute_via_moveit=False,
        use_move_group_action=True
    )

    node.get_logger().info("等待关节状态...")
    time.sleep(2)

    # 设置目标关节角度 - 第1关节移动 +0.3 rad
    target = [0.0] * 7
    target[0] = 0.3  # 第一个关节移动 0.3 rad

    node.get_logger().info(f"目标关节: {target}")
    node.get_logger().info("开始规划...")

    import threading
    spin_thread = threading.Thread(target=lambda: executor.spin(), daemon=True)
    spin_thread.start()

    # 规划
    trajectory = moveit2.plan(joint_positions=target)
    if trajectory:
        node.get_logger().info("规划成功，执行...")
        moveit2.execute(trajectory)
        moveit2.wait_until_executed()
        node.get_logger().info("移动完成!")
    else:
        node.get_logger().error("规划失败!")

    rclpy.shutdown()

if __name__ == "__main__":
    main()
