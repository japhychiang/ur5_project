#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
TaskManager测试脚本
验证两阶段视觉对位业务流程（单位：mm/deg）
"""

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app.TaskManager import TaskManager


def test_assembly_flow():
    """测试完整装配流程"""
    print("=" * 70)
    print("TaskManager测试 - 两阶段视觉对位装配流程")
    print("=" * 70)
    
    tm = TaskManager()
    
    print("\n[测试1] 启动装配任务")
    success = tm.start_assembly()
    print(f"  启动结果: {'✓ 成功' if success else '✗ 失败'}")
    
    if not success:
        print("  启动失败，终止测试")
        return
    
    print("\n[测试2] 阶段一：姿态对齐")
    result = tm.phase_one_alignment()
    print(f"  阶段一结果: {'✓ 成功' if result['success'] else '✗ 失败'}")
    if result['success']:
        print(f"  中心位置(相机系): {result['center_pose_camera'][:3]}")
        print(f"  法兰坐标系位姿: {result['flange_pose']}")
        print(f"  相对姿态偏移(度): {result['delta_rpy_deg']}")
        print(f"  机器人基坐标系位姿: {result['base_pose']}")
        print(f"  新法兰位姿: {result['new_flange_pose']}")
    
    print("\n[测试3] 阶段二：中心拟合")
    result = tm.phase_two_fitting()
    print(f"  阶段二结果: {'✓ 成功' if result['success'] else '✗ 失败'}")
    if result['success']:
        print(f"  拟合中心位置: {result['fitted_center'][:3]}")
        print(f"  拟合误差: {result['fit_error']:.6f} mm")
        print(f"  相对位置偏移(mm): {result['delta_xyz_mm']}")
        print(f"  相对姿态偏移(度): {result['delta_rpy_deg']}")
    
    print("\n[测试4] 完成装配任务")
    result = tm.complete_assembly()
    print(f"  完成结果: {'✓ 成功' if result['success'] else '✗ 失败'}")
    
    print("\n" + "=" * 70)
    print("测试完成")
    print("=" * 70)


def test_robot_movement():
    """测试机器人移动功能（绝对移动和相对移动，mm/deg）"""
    print("\n\n" + "=" * 70)
    print("UR5适配器测试 - 绝对移动 vs 相对移动（mm/deg）")
    print("=" * 70)
    
    from robot.UR5Adapter import UR5Adapter
    
    robot = UR5Adapter()
    
    print("\n[测试1] 连接机器人")
    robot.connect()
    
    print("\n[测试2] 绝对位置移动")
    initial_pose = robot.get_tcp_pose()
    print(f"  初始位姿(mm/deg): {initial_pose}")

    target_pose = [-695.85, -232.89, 273.72, 170.80, -52.89, 1.2]
    robot.move_to(target_pose)
    
    current_pose = robot.get_tcp_pose()
    print(f"  移动后位姿(mm/deg): {current_pose}")
    
    print("\n[测试3] 相对位置移动（基于齐次矩阵级联）")
    delta_pose = [50, 50, 0, 0, 0, 10]
    robot.move_relative(delta_pose)
    
    current_pose = robot.get_tcp_pose()
    print(f"  相对移动后位姿(mm/deg): {current_pose}")
    
    print("\n[测试4] 保存采样点")
    robot.save_sample_point('capture_point_1')
    
    print("\n[测试5] 返回采样点")
    robot.return_to_sample_point('capture_point_1')
    
    current_pose = robot.get_tcp_pose()
    print(f"  返回后位姿(mm/deg): {current_pose}")
    
    print("\n[测试6] 断开连接")
    robot.disconnect()
    
    print("\n" + "=" * 70)
    print("机器人移动测试完成")
    print("=" * 70)


def test_return_to_sample_point():
    """测试返回采样点功能（采样点坐标：[-453.55, -198.15, 480.67, 173.30, -47.24, 0.34]）"""
    print("\n\n" + "=" * 70)
    print("UR5适配器测试 - 返回采样点")
    print("=" * 70)
    
    from robot.UR5Adapter import UR5Adapter
    
    robot = UR5Adapter()
    
    print("\n[测试1] 连接机器人")
    robot.connect()
    
    sample_point_pose = [-695.85, -232.89, 273.72, 170.80, -52.89, 1.2]
    print(f"\n[测试2] 设置采样点 'home_position'")
    print(f"  采样点位姿(mm/deg): {sample_point_pose}")
    robot.set_sample_point('home_position', sample_point_pose)
    
    print("\n[测试3] 移动到其他位置")
    current_pose = robot.get_tcp_pose()
    print(f"  当前位姿(mm/deg): {current_pose}")
    
    other_pose =[-695.85, -232.89, 350.0, 170.80, -52.89, 1.2]
    robot.move_to(other_pose)
    
    current_pose = robot.get_tcp_pose()
    print(f"  移动后位姿(mm/deg): {current_pose}")
    
    print("\n[测试4] 返回采样点 'home_position'")
    success = robot.return_to_sample_point('home_position')
    print(f"  返回结果: {'✓ 成功' if success else '✗ 失败'}")
    
    current_pose = robot.get_tcp_pose()
    print(f"  返回后位姿(mm/deg): {current_pose}")
    
    print("\n[测试5] 验证是否到达目标位置")
    target_pose = robot.sample_points['home_position']
    position_error = [
        abs(current_pose[i] - target_pose[i]) for i in range(3)
    ]
    print(f"  目标位置(mm): {target_pose[:3]}")
    print(f"  当前位置(mm): {current_pose[:3]}")
    print(f"  位置误差(mm): {position_error}")
    
    max_error = max(position_error)
    if max_error < 1.0:
        print(f"  ✓ 位置误差在允许范围内（最大误差: {max_error:.3f} mm）")
    else:
        print(f"  ✗ 位置误差超过允许范围（最大误差: {max_error:.3f} mm）")
    
    print("\n[测试6] 断开连接")
    robot.disconnect()
    
    print("\n" + "=" * 70)
    print("返回采样点测试完成")
    print("=" * 70)


if __name__ == "__main__":
     test_assembly_flow()
    # test_robot_movement()
    # test_return_to_sample_point()