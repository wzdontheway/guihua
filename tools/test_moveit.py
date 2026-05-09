#!/usr/bin/env python3
"""MoveIt2 双臂测试 - 让左臂移动到目标位置"""
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetMotionSequence, ExecuteTrajectory
from geometry_msgs.msg import Pose
import sys

def main():
    rclpy.init(args=sys.argv)
    node = rclpy.node.Node('moveit_test_client')

    # 等待 service 可用
    node.get_logger().info("等待 move_group service...")
    client = node.create_client(GetMotionSequence, '/plan_sequence_path')
    if not client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error("Service 不可用!")
        return

    # 创建运动序列请求
    req = GetMotionSequence.Request()
    req.planning_group = "jaka_kargo_arm_l"

    # 请求计划
    node.get_logger().info("发送规划请求...")
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)

    if future.result() and future.result().response.success:
        node.get_logger().info("规划成功!")
    else:
        node.get_logger().warn(f"规划失败: {future.result()}")

    rclpy.shutdown()

if __name__ == "__main__":
    main()
