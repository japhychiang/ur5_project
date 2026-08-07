#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
UR5机器人适配器（RTDE版本）
基于UR机器人RTDE接口实现实际通信，支持绝对位置移动和相对位置移动

RTDE (Real-Time Data Exchange) 是UR机器人的实时数据交换协议：
- RTDEControlInterface: 用于发送运动指令和控制命令
- RTDEReceiveInterface: 用于接收机器人实时状态数据

坐标单位：
- 位置：毫米(mm)
- 姿态：度(deg)

移动模式：
- move_to: 绝对位置移动，目标位姿基于机器人基座标系
- move_relative: 相对位置移动，基于齐次矩阵级联计算目标位姿

齐次矩阵级联原理：
  T_target = T_current · T_delta
  其中 T_current 是当前TCP位姿的齐次矩阵（基坐标系）
       T_delta 是相对法兰坐标系的增量齐次矩阵
       T_target 是目标TCP位姿的齐次矩阵（基坐标系）

采样点管理：
- save_sample_point: 保存当前位置为采样点
- return_to_sample_point: 返回已保存的采样点
"""

import sys
import os
import math
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from robot.RobotInterface import RobotInterface
from robot.transform_utils import (
    pose_to_homogeneous,
    homogeneous_to_pose,
    multiply_transforms,
    mmdeg_to_mrad,
    mrad_to_mmdeg
)


class UR5Adapter(RobotInterface):
    """
    UR5机器人适配器（RTDE版本）
    实现RobotInterface定义的接口，基于RTDE进行实际通信
    """

    def __init__(self, robot_ip="192.168.2.50"):
        """
        初始化UR5适配器
        
        参数：
            robot_ip: 机器人IP地址
        """
        self.robot_ip = robot_ip
        self.connected = False
        
        # RTDE接口实例
        self.rtde_c = None
        self.rtde_r = None
        
        # 当前状态（单位：mm, deg）
        self.current_tcp_pose = [0.0, -500.0, 500.0, 0.0, 180.0, 0.0]
        self.current_joints = [0.0, -90.0, 90.0, -90.0, -90.0, 0.0]
        
        # 采样点缓存
        self.sample_points = {}
        
        # 运动状态
        self.running = False
        
        print(f"UR5适配器初始化完成")
        print(f"  机器人IP: {robot_ip}")
        print(f"  当前TCP位姿(mm, deg): {self.current_tcp_pose}")

    def connect(self):
        """
        建立与机器人的RTDE连接
        
        返回：
            bool: 连接是否成功
        """
        print(f"\n[UR5] 连接机器人: {self.robot_ip}")
        
        try:
            from rtde_control import RTDEControlInterface
            from rtde_receive import RTDEReceiveInterface
            
            self.rtde_c = RTDEControlInterface(self.robot_ip)
            self.rtde_r = RTDEReceiveInterface(self.robot_ip)
            self.connected = True
            
            pose_m_rad = self.rtde_r.getActualTCPPose()
            if pose_m_rad is not None:
                self.current_tcp_pose = mrad_to_mmdeg(pose_m_rad)
            
            joints_rad = self.rtde_r.getActualQ()
            if joints_rad is not None:
                self.current_joints = [math.degrees(j) for j in joints_rad]
            
            print(f"[UR5] ✓ RTDE连接成功")
            print(f"[UR5]   当前TCP位姿(mm, deg): {self.current_tcp_pose}")
            print(f"[UR5]   当前关节角度(deg): {self.current_joints}")
            return True
            
        except ImportError as e:
            print(f"[UR5] ✗ RTDE库导入失败: {e}")
            print(f"[UR5]   请安装: pip install ur-rtde")
            return False
        except Exception as e:
            print(f"[UR5] ✗ RTDE连接失败: {e}")
            return False

    def disconnect(self):
        """断开与机器人的RTDE连接"""
        if self.connected:
            print(f"\n[UR5] 断开RTDE连接")
            
            if self.rtde_c:
                try:
                    self.rtde_c.stopScript()
                    self.rtde_c.disconnect()
                except Exception as e:
                    print(f"[UR5]   控制接口断开异常: {e}")
            
            if self.rtde_r:
                try:
                    self.rtde_r.disconnect()
                except Exception as e:
                    print(f"[UR5]   接收接口断开异常: {e}")
            
            self.rtde_c = None
            self.rtde_r = None
            self.connected = False
            print(f"[UR5] ✓ 连接已断开")

    def move_to(self, target_pose, speed=80, acceleration=500, wait=True):
        """
        绝对位置移动：移动到目标位姿（基于机器人基座标系）
        
        参数：
            target_pose: 目标位姿 [x, y, z, rx, ry, rz]，单位：mm 和 deg
            speed: 运动速度（mm/s），默认10
            acceleration: 加速度（mm/s²），默认50
            wait: 是否等待运动结束，默认True
        
        返回：
            bool: 运动是否成功
        """
        if not self.connected:
            print(f"[UR5] ✗ 未连接，请先调用connect()")
            return False
        
        if not self.rtde_c:
            print(f"[UR5] ✗ RTDE控制接口未初始化")
            return False
        
        print(f"\n[UR5] 绝对位置移动到目标位姿:")
        print(f"  目标(mm, deg): {target_pose}")
        print(f"  速度: {speed} mm/s, 加速度: {acceleration} mm/s²")
        print(f"  等待结束: {wait}")
        
        if not self._check_boundary(target_pose):
            print(f"[UR5] ✗ 目标位姿超出安全边界")
            return False
        
        try:
            target_m_rad = mmdeg_to_mrad(target_pose)
            
            self.running = True
            self.rtde_c.moveL(target_m_rad, speed / 1000.0, acceleration / 1000.0, not wait)
            
            if wait:
                pose_m_rad = self.rtde_r.getActualTCPPose()
                if pose_m_rad is not None:
                    self.current_tcp_pose = mrad_to_mmdeg(pose_m_rad)
                
                self.running = False
                print(f"[UR5] ✓ 运动完成")
                print(f"  当前TCP位姿(mm, deg): {self.current_tcp_pose}")
            
            return True
            
        except Exception as e:
            print(f"[UR5] ✗ 移动失败: {e}")
            self.running = False
            return False

    def move_relative(self, delta_pose, speed=80, acceleration=500, wait=True):
        """
        相对位置移动：基于齐次矩阵级联计算目标位姿
        
        齐次矩阵级联原理：
          T_target = T_current · T_delta
          其中 T_current: 当前TCP位姿的齐次矩阵（基坐标系）
               T_delta: 相对法兰坐标系的增量齐次矩阵
               T_target: 目标TCP位姿的齐次矩阵（基坐标系）
        
        参数：
            delta_pose: 偏移量 [dx, dy, dz, drx, dry, drz]，单位：mm 和 deg
            speed: 运动速度（mm/s），默认50
            acceleration: 加速度（mm/s²），默认300
            wait: 是否等待运动结束，默认True
        
        返回：
            bool: 运动是否成功
        """
        if not self.connected:
            print(f"[UR5] ✗ 未连接，请先调用connect()")
            return False
        
        if not self.rtde_c:
            print(f"[UR5] ✗ RTDE控制接口未初始化")
            return False
        
        print(f"\n[UR5] 相对位置移动:")
        print(f"  偏移量(mm, deg): {delta_pose}")
        print(f"  速度: {speed} mm/s, 加速度: {acceleration} mm/s²")
        
        current_pose = self.get_tcp_pose()
        if current_pose is None:
            print(f"[UR5] ✗ 获取当前位姿失败")
            return False
        
        # 性能优化：如果只有平移，直接计算，跳过矩阵运算
        if delta_pose[3] == 0 and delta_pose[4] == 0 and delta_pose[5] == 0:
            target_pose = [
                current_pose[0] + delta_pose[0],
                current_pose[1] + delta_pose[1],
                current_pose[2] + delta_pose[2],
                current_pose[3],
                current_pose[4],
                current_pose[5]
            ]
        else:
            # 使用齐次矩阵级联计算目标位姿
            T_current = pose_to_homogeneous(current_pose)
            T_delta = pose_to_homogeneous(delta_pose)
            T_target = multiply_transforms(T_current, T_delta)
            target_pose = homogeneous_to_pose(T_target)
        
        print(f"  当前TCP位姿(mm, deg): {current_pose}")
        print(f"  目标TCP位姿(mm, deg): {target_pose}")
        
        if not self._check_boundary(target_pose):
            print(f"[UR5] ✗ 目标位姿超出安全边界")
            return False
        
        return self.move_to(target_pose, speed, acceleration, wait)

    def move_joint(self, target_joints, speed=30, acceleration=100, wait=True):
        """
        关节空间运动
        
        参数：
            target_joints: 目标关节角度 [j1, j2, j3, j4, j5, j6]，单位：deg
            speed: 关节速度（deg/s），默认30
            acceleration: 关节加速度（deg/s²），默认100
            wait: 是否等待运动结束，默认True
        
        返回：
            bool: 运动是否成功
        """
        if not self.connected:
            print(f"[UR5] ✗ 未连接，请先调用connect()")
            return False
        
        if not self.rtde_c:
            print(f"[UR5] ✗ RTDE控制接口未初始化")
            return False
        
        print(f"\n[UR5] 关节空间运动:")
        print(f"  目标关节(deg): {target_joints}")
        print(f"  速度: {speed} deg/s, 加速度: {acceleration} deg/s²")
        
        if not self._check_joint_boundary(target_joints):
            print(f"[UR5] ✗ 关节角度超出安全边界")
            return False
        
        try:
            target_joints_rad = [math.radians(j) for j in target_joints]
            
            self.running = True
            self.rtde_c.moveJ(target_joints_rad, math.radians(speed), math.radians(acceleration), not wait)
            
            if wait:
                joints_rad = self.rtde_r.getActualQ()
                if joints_rad is not None:
                    self.current_joints = [math.degrees(j) for j in joints_rad]
                
                self.running = False
                print(f"[UR5] ✓ 关节运动完成")
                print(f"  当前关节(deg): {self.current_joints}")
            
            return True
            
        except Exception as e:
            print(f"[UR5] ✗ 关节运动失败: {e}")
            self.running = False
            return False

    def get_tcp_pose(self):
        """
        获取当前TCP位姿
        
        返回：
            list: 当前TCP位姿 [x, y, z, rx, ry, rz]，单位：mm 和 deg
        """
        if not self.connected or not self.rtde_r:
            return self.current_tcp_pose[:]
        
        try:
            pose_m_rad = self.rtde_r.getActualTCPPose()
            print(f"  原始TCP位姿(m, rad): {pose_m_rad}")
            if pose_m_rad is not None:
                self.current_tcp_pose = mrad_to_mmdeg(pose_m_rad)
            return self.current_tcp_pose[:]
        except Exception as e:
            print(f"[UR5] ✗ 获取TCP位姿失败: {e}")
            return self.current_tcp_pose[:]

    def get_joint_positions(self):
        """
        获取当前关节位置
        
        返回：
            list: 当前关节角度 [j1, j2, j3, j4, j5, j6]，单位：deg
        """
        if not self.connected or not self.rtde_r:
            return self.current_joints[:]
        
        try:
            joints_rad = self.rtde_r.getActualQ()
            if joints_rad is not None:
                self.current_joints = [math.degrees(j) for j in joints_rad]
            return self.current_joints[:]
        except Exception as e:
            print(f"[UR5] ✗ 获取关节位置失败: {e}")
            return self.current_joints[:]

    def get_robot_state(self):
        """
        批量获取机器人状态（性能优化：减少RTDE通信次数）
        
        返回：
            dict: 包含TCP位姿、关节位置、TCP速度等
        """
        if not self.connected or not self.rtde_r:
            return {
                'tcp_pose': self.current_tcp_pose[:],
                'joints': self.current_joints[:],
                'tcp_speed': [0, 0, 0]
            }
        
        try:
            return {
                'tcp_pose': mrad_to_mmdeg(self.rtde_r.getActualTCPPose()),
                'joints': [math.degrees(j) for j in self.rtde_r.getActualQ()],
                'tcp_speed': self.rtde_r.getActualTCPSpeed()
            }
        except Exception as e:
            print(f"[UR5] ✗ 获取状态失败: {e}")
            return {
                'tcp_pose': self.current_tcp_pose[:],
                'joints': self.current_joints[:],
                'tcp_speed': [0, 0, 0]
            }

    def wait_for_motion(self, timeout=30.0, check_interval=0.1):
        """
        等待机器人运动结束
        
        参数：
            timeout: 超时时间（秒），默认30秒
            check_interval: 检查间隔（秒），默认0.1秒
        
        返回：
            bool: 是否在超时前运动结束
        """
        if not self.connected:
            print(f"[UR5] ✗ 未连接")
            return False
        
        print(f"\n[UR5] 等待运动结束，超时: {timeout}s")
        
        start_time = time.time()
        while time.time() - start_time < timeout:
            if not self.is_running():
                print(f"[UR5] ✓ 运动结束")
                
                pose_m_rad = self.rtde_r.getActualTCPPose()
                if pose_m_rad is not None:
                    self.current_tcp_pose = mrad_to_mmdeg(pose_m_rad)
                
                return True
            
            time.sleep(check_interval)
        
        print(f"[UR5] ✗ 运动超时")
        return False

    def save_sample_point(self, name):
        """
        保存当前位置为采样点
        
        参数：
            name: 采样点名称
        
        返回：
            bool: 是否保存成功
        """
        current_pose = self.get_tcp_pose()
        self.sample_points[name] = current_pose[:]
        print(f"[UR5] ✓ 采样点 '{name}' 已保存: {current_pose}")
        return True

    def set_sample_point(self, name, pose):
        """
        直接设置采样点（不依赖当前位置）
        
        参数：
            name: 采样点名称
            pose: 采样点位姿 [x, y, z, rx, ry, rz]，单位：mm, deg
        
        返回：
            bool: 是否设置成功
        """
        self.sample_points[name] = pose[:]
        print(f"[UR5] ✓ 采样点 '{name}' 已设置: {pose}")
        return True

    def return_to_sample_point(self, name, speed=100, acceleration=500, wait=True):
        """
        返回已保存的采样点
        
        参数：
            name: 采样点名称
            speed: 运动速度（mm/s），默认100
            acceleration: 加速度（mm/s²），默认500
            wait: 是否等待运动结束，默认True
        
        返回：
            bool: 是否返回成功
        """
        if name not in self.sample_points:
            print(f"[UR5] ✗ 采样点 '{name}' 不存在")
            return False
        
        target_pose = self.sample_points[name]
        print(f"\n[UR5] 返回采样点 '{name}': {target_pose}")
        return self.move_to(target_pose, speed, acceleration, wait)

    def stop(self):
        """停止机器人运动"""
        if self.connected and self.rtde_c:
            print(f"\n[UR5] 停止运动")
            try:
                self.rtde_c.stopJ()
                self.running = False
            except Exception as e:
                print(f"[UR5] ✗ 停止运动失败: {e}")

    def pause(self):
        """暂停机器人运动"""
        if self.connected and self.rtde_c:
            print(f"\n[UR5] 暂停运动")
            try:
                self.rtde_c.servoStop()
                self.running = False
            except Exception as e:
                print(f"[UR5] ✗ 暂停运动失败: {e}")

    def resume(self):
        """恢复机器人运动"""
        print(f"\n[UR5] 恢复运动")

    def is_running(self):
        """
        检查机器人是否正在运动
        
        返回：
            bool: 是否正在运动
        """
        if not self.connected or not self.rtde_r:
            return self.running
        
        try:
            speed = self.rtde_r.getActualTCPSpeed()
            if speed is not None:
                linear_speed = math.sqrt(speed[0]**2 + speed[1]**2 + speed[2]**2)
                return linear_speed > 0.001
            
            return self.running
            
        except Exception as e:
            print(f"[UR5] ✗ 检查运动状态失败: {e}")
            return self.running

    def _check_boundary(self, pose):
        """
        检查位姿是否在安全边界内
        
        参数：
            pose: 位姿 [x, y, z, rx, ry, rz]，单位：mm, deg
        
        返回：
            bool: 是否在安全边界内
        """
        x, y, z = pose[0], pose[1], pose[2]
        x_min, x_max = -800, 800
        y_min, y_max = -800, 800
        z_min, z_max = -800, 1200
        
        return (x_min <= x <= x_max and
                y_min <= y <= y_max and
                z_min <= z <= z_max)

    def _check_joint_boundary(self, joints):
        """
        检查关节角度是否在安全边界内
        
        参数：
            joints: 关节角度 [j1, j2, j3, j4, j5, j6]，单位：deg
        
        返回：
            bool: 是否在安全边界内
        """
        limits = [
            [-270, 270],   # j1
            [-168, 168],   # j2
            [-168, 168],   # j3
            [-180, 180],   # j4
            [-168, 168],   # j5
            [-360, 360]    # j6
        ]
        
        for i, joint in enumerate(joints):
            if not (limits[i][0] <= joint <= limits[i][1]):
                return False
        
        return True


     #定义一个UR5的功能，获取当前TCP位姿，然后转为齐次变换矩阵，要注意TCP的位姿顺序
    def UR5tcp_transform_homogeneous(self):
        """
        获取当前TCP位姿的齐次变换矩阵
        
        返回：
            np.ndarray: 4x4齐次变换矩阵
        """
        current_pose = self.get_tcp_pose()
        return pose_to_homogeneous(current_pose)
