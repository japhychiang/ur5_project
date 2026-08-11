#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
任务管理器（简化版）
实现锁杆对位装配的核心业务流程，包括两阶段视觉对位逻辑

业务流程：
1. 阶段一：姿态对齐
   - 绝对位置移动至4孔采集点（基座标系，mm/deg）
   - 触发视觉采集（4孔）
   - 调用CoordinateService计算工件位姿和相对偏移
   - 相对位置移动调整法兰姿态

2. 阶段二：中心拟合
   - 绝对位置移动至4组孔位采集点（基座标系，mm/deg）
   - 触发视觉采集（每组孔位）
   - 调用CoordinateService进行中心拟合计算和相对偏移
   - 相对位置移动调整到位姿

设计原则：
- 直接调用 services/CoordinateService 进行坐标转换和算法计算
- 直接调用 services/VisionService 进行视觉触发
- 机器人控制调用 robot/UR5Adapter
- 坐标单位：mm（位置）、deg（姿态）
- move_to: 绝对位置移动（到达采样点）
- move_relative: 相对位置移动（视觉调整，基于齐次矩阵级联）
- 所有运动默认等待结束，确保数据一致性
"""

import sys
import os
import math
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from services.CoordinateService import CoordinateService
from services.VisionService import VisionService, VisionStatus
from robot.UR5Adapter import UR5Adapter
from utils.math_utils import get_transform_matrix
from robot.transform_utils import homogeneous_to_pose
from utils.logger import Logger

logger = Logger()


class TaskManager:
    """
    任务管理器
    负责装配流程步骤编排、机器人控制、视觉触发等业务逻辑
    
    属性：
        robot: 机器人适配器实例
        vision: 视觉服务实例
        coordinate: 坐标转换服务实例
        current_phase: 当前阶段（idle/phase_one/phase_two/finished）
    """

    def __init__(self):
        """初始化任务管理器"""
        self.robot = UR5Adapter()
        self.vision = VisionService()
        self.coordinate = CoordinateService()
        self.current_phase = 'idle'
        self.phase_one_result = None
        self.phase_two_result = None
        
        print("\n任务管理器初始化完成")
        print(f"  当前阶段: {self.current_phase}")

    def start_assembly(self):
        """
        启动装配任务
        
        返回：
            bool: 是否启动成功
        """
        print("\n" + "=" * 60)
        print("启动装配任务")
        print("=" * 60)
        
        print("\n[步骤1] 连接机器人")
        if not self.robot.connect():
            print("✗ 机器人连接失败")
            return False
        
        print("\n[步骤2] 连接视觉系统")
        if not self.vision.connect():
            print("✗ 视觉系统连接失败")
            return False
        
        print("\n✓ 系统初始化完成")
        return True

    def phase_one_alignment(self):
        """
        阶段一：姿态对齐
        
        流程：
        1. 绝对位置移动至4孔采集点（基座标系，mm/deg）
        2. 等待运动结束
        3. 触发视觉采集（4孔）
        4. 加载视觉检测结果
        5. 调用CoordinateService计算相对偏移
        6. 相对位置移动调整法兰姿态（基于齐次矩阵级联）
        7. 等待运动结束
        
        返回：
            dict: 阶段一结果
        """
        print("\n" + "=" * 60)
        print("阶段一：姿态对齐")
        print("=" * 60)
        
        self.current_phase = 'phase_one'
        
        # 步骤1：绝对位置移动至4孔采集点（mm/deg）
        print("\n[步骤1] 绝对位置移动至4孔采集点")
        capture_pose = [-695.85, -232.89, 273.72, 170.80, -52.89, 1.2]
        print(f"  目标位姿(mm/deg): {capture_pose}")
        
        if not self.robot.move_to(capture_pose):
            return {'success': False, 'message': '移动至采集点失败'}
        
        # 步骤2：等待运动结束
        print("\n[步骤2] 等待运动结束")
        if not self.robot.wait_for_motion():
            return {'success': False, 'message': '运动超时'}
        
        # 步骤3：触发视觉采集并加载结果（循环直到加载成功）
        print("\n[步骤3] 触发视觉采集（4孔）")
        vision_data, success, msg = self.vision.trigger_and_load(max_retries=3, check_null=False)

        if not success:
            return {'success': False, 'message': msg}

        # 步骤3.1：读取当前法兰位姿（与图像采集一一对应）,手动调整，选择自动获取UR5当前TCP位姿或者从文件加载位姿
        # try:
        #     flange_pose_dict = self.coordinate._load_flange_pose()
        # except Exception as e:
        #     return {'success': False, 'message': f'读取法兰位姿失败: {e}'}
        # 获取UR5当前TCP位姿
        flange_pose_dict = self.robot.get_tcp_pose()
        logger.info(f"  当前机器人TCP位姿: {flange_pose_dict}")
        if flange_pose_dict is None:
            return {'success': False, 'message': '获取机器人状态失败'}

        # 步骤4：调用CoordinateService计算相对偏移
        print("\n[步骤4] 调用坐标转换服务计算相对偏移")
        result, success, msg = self.coordinate.phase_one_alignment(vision_data, flange_pose_dict)

        if not success:
            return {'success': False, 'message': msg}

        center_pose = result['center_pose']
        flange_pose = result['flange_pose']
        delta_rpy_deg = result['delta_pose']
        base_pose = result['base_pose']

        print(f"  中心位置(相机系): {center_pose[:3]}")
        print(f"  法兰坐标系下位姿: {flange_pose}")
        print(f"  相对姿态偏移(度): {delta_rpy_deg}")
        print(f"  机器人基坐标系位姿: {base_pose}")
        logger.info(f"  法兰坐标系下位姿: {flange_pose}")
        logger.info(f"  机器人基坐标系位姿: {base_pose}")


        #步骤5：采用基于基座标系的位姿调整法兰姿态，
        # 首先基于flange_pose_dict划分出位置信息并组合计算的base_pose中姿态信息，重新组成需要移动的新姿态new_pose
        print("\n[步骤5] 基于机器人基座标系移动调整法兰姿态")
        new_flange_pose =  flange_pose_dict[0:3] +base_pose[3:]
        print(f"  新法兰位姿: {new_flange_pose}")
        if not self.robot.move_to(new_flange_pose):
            return {'success': False, 'message': '移动至新法兰位姿失败'}

        # 步骤5：相对位置移动调整法兰姿态（基于齐次矩阵级联）
        # print("\n[步骤5] 相对位置移动调整法兰姿态")
        # delta_pose = [
        #     0,          # dx (mm)
        #     0,          # dy (mm)
        #     0,          # dz (mm)
        #     delta_rpy_deg[0],  # drx (deg)
        #     delta_rpy_deg[1],  # dry (deg)
        #     delta_rpy_deg[2]   # drz (deg)
        # ]
        
        # if not self.robot.move_relative(delta_pose):
        #     return {'success': False, 'message': '姿态调整失败'}
        
        # 步骤6：等待运动结束
        print("\n[步骤6] 等待运动结束")
        if not self.robot.wait_for_motion():
            return {'success': False, 'message': '姿态调整运动超时'}
        
        print("\n✓ 阶段一完成")
        
        self.phase_one_result = {
            'success': True,
            'message': '姿态对齐成功',
            'center_pose_camera': center_pose,
            'flange_pose': flange_pose,
            'delta_rpy_deg': delta_rpy_deg,
            'base_pose': base_pose,
            'new_flange_pose': new_flange_pose
        }
        
        return self.phase_one_result

    def phase_two_fitting(self):
        """
        阶段二：中心拟合

        流程：
        1. 绝对位置移动至4组孔位采集点（基座标系，mm/deg）
        2. 等待运动结束
        3. 触发视觉采集（每组孔位），同步读取法兰位姿
        4. 调用CoordinateService进行中心拟合（机器人基坐标系）
        5. 绝对定位移动到拟合中心（机器人基坐标系）
        6. 等待运动结束

        返回：
            dict: 阶段二结果（拟合中心为机器人基坐标系位姿）
        """
        print("\n" + "=" * 60)
        print("阶段二：中心拟合")
        print("=" * 60)

        self.current_phase = 'phase_two'

        # 预定义的4个采集点位置（法兰坐标系，mm）
        current_pose = self.robot.get_tcp_pose()
        if current_pose is None:
            return {'success': False, 'message': '获取当前TCP位姿失败，未连接或通信异常'}

        capture_points = [
            current_pose[:],
            current_pose[:]
      #      [-300.41, -464.46,281.82]+current_pose[3:],
        ]

        vision_data_list = []
        flange_pose_list = []

        # 步骤1：4组孔位采集（绝对位置移动）
        for i, point in enumerate(capture_points):
            print(f"\n[步骤1-{i+1}] 绝对位置移动至采集点 {i+1}")
            # 直接使用预定义采集点位姿（已包含位置+姿态，无需再次读取TCP）
            target_pose = point[:]
            print(f"  目标位姿(mm/deg): {target_pose}")

            if not self.robot.move_to(target_pose):
                return {'success': False, 'message': f'移动至采集点{i+1}失败'}

            print(f"[步骤1-{i+1}] 等待运动结束")
            if not self.robot.wait_for_motion():
                return {'success': False, 'message': f'采集点{i+1}运动超时'}

            print(f"[步骤1-{i+1}] 触发视觉采集")
            vision_data, success, msg = self.vision.trigger_and_load(max_retries=3, check_null=True)

            if success:
                # 读取当前法兰位姿（与图像采集一一对应）
                # try:
                #     flange_pose_dict = self.coordinate._load_flange_pose()
                # except Exception as e:
                #     print(f"  ✗ 读取法兰位姿失败: {e}，跳过该采集点")
                #     continue
                flange_pose_dict = self.robot.get_tcp_pose()
                vision_data_list.append(vision_data)
                flange_pose_list.append(flange_pose_dict)
                print(f"  ✓ 采集成功")
            else:
                print(f"  ✗ 采集失败: {msg}")

        # 步骤2：调用CoordinateService进行中心拟合（机器人基坐标系）
        print("\n[步骤2] 调用坐标转换服务进行中心拟合计算")
        result, success, msg = self.coordinate.phase_two_fitting(vision_data_list, flange_pose_list)

        if not success:
            return {'success': False, 'message': msg}

        fitted_center = result['fitted_center']
        fit_error = result['fit_error']

        print(f"  拟合中心位置(机器人基坐标系): {fitted_center[:3]}")
        print(f"  拟合误差: {fit_error:.6f} mm")

        # 步骤3：绝对定位移动到拟合中心（机器人基坐标系）
        print("\n[步骤3] 绝对定位移动到拟合中心")
        # fitted_center [x,y,z,qw,qx,qy,qz]（m+四元数）→ [x,y,z,rx,ry,rz]（mm+deg旋转向量）
        logger.debug(f"[转换前] fitted_center(米+四元数): {fitted_center}")
        logger.debug(f"  位置(x,y,z): [{fitted_center[0]:.6f}, {fitted_center[1]:.6f}, {fitted_center[2]:.6f}] m")
        logger.debug(f"  姿态(qw,qx,qy,qz): [{fitted_center[3]:.6f}, {fitted_center[4]:.6f}, {fitted_center[5]:.6f}, {fitted_center[6]:.6f}]")

        T_target, _, _ = get_transform_matrix(fitted_center)
        logger.debug(f"[转换中间] T_target 齐次矩阵:\n{T_target}")

        target_pose = homogeneous_to_pose(T_target)

        logger.debug(f"[转换后] target_pose(mm+deg旋转向量): {target_pose}")
        logger.debug(f"  位置(x,y,z): [{target_pose[0]:.3f}, {target_pose[1]:.3f}, {target_pose[2]:.3f}] mm")
        logger.debug(f"  姿态(rx,ry,rz): [{target_pose[3]:.3f}, {target_pose[4]:.3f}, {target_pose[5]:.3f}] deg")
        

        if not self.robot.move_to(target_pose):
            return {'success': False, 'message': '绝对定位失败'}

        # 步骤4：等待运动结束
        print("\n[步骤4] 等待运动结束")
        if not self.robot.wait_for_motion():
            return {'success': False, 'message': '绝对定位运动超时'}

        print("\n✓ 阶段二完成")

        self.phase_two_result = {
            'success': True,
            'message': '中心拟合成功',
            'fitted_center': fitted_center,
            'fit_error': fit_error
        }

        return self.phase_two_result

    def complete_assembly(self):
        """
        完成装配任务
        
        返回：
            dict: 装配结果
        """
        print("\n" + "=" * 60)
        print("完成装配任务")
        print("=" * 60)
        
        self.current_phase = 'finished'
        
        self.robot.disconnect()
        self.vision.disconnect()
        
        return {
            'success': True,
            'message': '装配任务完成',
            'phase_one_result': self.phase_one_result,
            'phase_two_result': self.phase_two_result
        }