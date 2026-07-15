#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
机器人接口定义
定义所有机器人必须实现的统一接口，屏蔽品牌差异

坐标单位：
- 位置：毫米(mm)
- 姿态：度(deg)
"""


class RobotInterface:
    """
    机器人接口基类
    所有机器人适配器必须继承此类并实现所有抽象方法
    """

    def connect(self):
        """
        建立与机器人的连接
        
        返回：
            bool: 连接是否成功
        """
        raise NotImplementedError

    def disconnect(self):
        """断开与机器人的连接"""
        raise NotImplementedError

    def move_to(self, target_pose, speed=100, acceleration=500, wait=True):
        """
        绝对位置移动：移动到目标位姿（基于机器人基座标系）
        
        参数：
            target_pose: 目标位姿 [x, y, z, rx, ry, rz]，单位：mm 和 deg
            speed: 运动速度（mm/s），默认100
            acceleration: 加速度（mm/s²），默认500
            wait: 是否等待运动结束，默认True
        
        返回：
            bool: 运动是否成功
        """
        raise NotImplementedError

    def move_relative(self, delta_pose, speed=50, acceleration=300, wait=True):
        """
        相对位置移动：基于当前法兰坐标系进行偏移移动（齐次矩阵级联）
        
        参数：
            delta_pose: 偏移量 [dx, dy, dz, drx, dry, drz]，单位：mm 和 deg
            speed: 运动速度（mm/s），默认50
            acceleration: 加速度（mm/s²），默认300
            wait: 是否等待运动结束，默认True
        
        返回：
            bool: 运动是否成功
        """
        raise NotImplementedError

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
        raise NotImplementedError

    def get_tcp_pose(self):
        """
        获取当前TCP位姿
        
        返回：
            list: 当前TCP位姿 [x, y, z, rx, ry, rz]，单位：mm 和 deg
        """
        raise NotImplementedError

    def get_joint_positions(self):
        """
        获取当前关节位置
        
        返回：
            list: 当前关节角度 [j1, j2, j3, j4, j5, j6]，单位：deg
        """
        raise NotImplementedError

    def get_robot_state(self):
        """
        批量获取机器人状态（性能优化：减少通信次数）
        
        返回：
            dict: 包含TCP位姿、关节位置、TCP速度等
        """
        raise NotImplementedError

    def wait_for_motion(self, timeout=30.0, check_interval=0.1):
        """
        等待机器人运动结束
        
        参数：
            timeout: 超时时间（秒），默认30秒
            check_interval: 检查间隔（秒），默认0.1秒
        
        返回：
            bool: 是否在超时前运动结束
        """
        raise NotImplementedError

    def save_sample_point(self, name):
        """
        保存当前位置为采样点
        
        参数：
            name: 采样点名称
        
        返回：
            bool: 是否保存成功
        """
        raise NotImplementedError

    def set_sample_point(self, name, pose):
        """
        直接设置采样点（不依赖当前位置）
        
        参数：
            name: 采样点名称
            pose: 采样点位姿 [x, y, z, rx, ry, rz]，单位：mm, deg
        
        返回：
            bool: 是否设置成功
        """
        raise NotImplementedError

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
        raise NotImplementedError

    def stop(self):
        """停止机器人运动"""
        raise NotImplementedError

    def pause(self):
        """暂停机器人运动"""
        raise NotImplementedError

    def resume(self):
        """恢复机器人运动"""
        raise NotImplementedError

    def is_running(self):
        """
        检查机器人是否正在运动
        
        返回：
            bool: 是否正在运动
        """
        raise NotImplementedError