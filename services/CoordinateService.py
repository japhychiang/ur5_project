#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from utils.config import Config
from utils.logger import Logger
from utils.math_utils import (
    get_transform_matrix,
    validate_vision_data,
    calculate_workpiece_orientation,
    calculate_point_center_pose,
    least_squares_fit,
    transform_pose,
    rotation_matrix_to_euler_deg
)


logger = Logger()


class CoordinateService:
    """
    视觉坐标转换服务类
    负责相机坐标系、法兰坐标系、工具坐标系之间的坐标转换
    实现两阶段算法：阶段   一姿态对齐、阶段二中心拟合
    """
    
    def __init__(self):
        # 加载手眼标定外参，获取相机→法兰的变换矩阵 T_flange_cam
        # 即：相机坐标系中的点，通过该矩阵转换到法兰坐标系
        self.T_flange_cam, _, _ = get_transform_matrix(Config.CAMERA_TO_FLANGE_POSE)
        logger.info("坐标转换服务初始化完成")
    
    def phase_one_alignment(self, vision_data):
        """
        阶段一：4孔姿态对齐算法
        通过4个特征孔的视觉检测数据，计算工件的中心位置和姿态
        
        参数：
            vision_data: 视觉检测数据列表，每组数据为 [x, y, z, qw, qx, qy, qz]
                        单位：位置(m)，四元数(无量纲)
        
        返回：
            dict: 包含中心位姿（相机坐标系）、姿态欧拉角（相机坐标系）、调整位姿（相机坐标系）、法兰位姿（法兰坐标系）
            bool: 是否成功
            str: 消息
        """
        try:
            # 1. 数据有效性验证：检查数据格式、数量、四元数归一化等
            valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
            if not is_valid:
                logger.error(f"阶段一数据验证失败: {msg}")
                return None, False, msg
            
            # 2. 计算4孔中心点的位姿（平均位置 + 平均四元数）
            center_pose = calculate_point_center_pose(vision_data)
            print(f'4孔中心位姿: {center_pose}')

            # 3. 计算工件姿态旋转矩阵（基于4个特征点的几何关系）
            R_matrix = calculate_workpiece_orientation(vision_data)
            
            # 4. 将旋转矩阵转换为欧拉角（单位：度），便于人工理解和调试
            euler_deg = rotation_matrix_to_euler_deg(R_matrix)
            
            # 5. 构建调整位姿：使用计算出的中心点四元数作为姿态
            adjust_pose = [0.0, 0.0, 0.0, center_pose[3], center_pose[4], center_pose[5], center_pose[6]]
            
            # 6. 将相机坐标系中的位姿转换到法兰坐标系
            flange_pose = transform_pose(adjust_pose, self.T_flange_cam)
            
            logger.info(f"阶段一姿态对齐完成 - 姿态: {euler_deg}")
            
            return {
                'center_pose': center_pose,           # 4孔中心位姿（相机坐标系）
                'orientation_euler_deg': euler_deg,    # 工件姿态（欧拉角，度）
                'adjust_pose': adjust_pose,           # 调整位姿（用于机器人移动），相机坐标系
                'flange_pose': flange_pose            # 法兰坐标系下的位姿
            }, True, "姿态对齐成功"
        
        except Exception as e:
            logger.error(f"阶段一姿态对齐失败: {e}")
            return None, False, str(e)
    
    def phase_two_fitting(self, vision_data_list):
        """
        阶段二：多点中心拟合算法
        通过4个点位的视觉检测数据，使用最小二乘法拟合综合装配基准中心
        
        参数：
            vision_data_list: 视觉检测数据列表的列表，每个点位一组检测数据
        
        返回：
            dict: 包含各点位中心、拟合中心、法兰位姿、偏移量、拟合误差
            bool: 是否成功
            str: 消息
        """
        try:
            # 存储每个点位计算得到的中心位姿
            center_poses = []
            
            # 1. 遍历每个点位，计算各自的中心位姿
            for idx, vision_data in enumerate(vision_data_list):
                valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=2)
                if not is_valid:
                    logger.warning(f"点位{idx+1}数据验证失败: {msg}")
                    continue
                
                center_pose = calculate_point_center_pose(vision_data)
                center_poses.append(center_pose)
                logger.info(f"点位{idx+1}中心位姿计算完成")
            
            # 2. 检查有效中心位姿数量，至少需要2个
            if len(center_poses) < 2:
                return None, False, f"有效中心位姿不足，需至少2个，实际{len(center_poses)}个"
            
            # 3. 使用最小二乘法拟合综合装配基准中心
            #    算法原理：计算所有点位中心的协方差矩阵，找到主方向，投影到主方向上
            #    取投影的中点作为拟合中心
            fit_result = least_squares_fit(center_poses)
            fitted_center = fit_result['fitted_center']
            
            # 4. 将拟合中心从相机坐标系转换到法兰坐标系
            flange_pose = transform_pose(fitted_center, self.T_flange_cam)
            
            # 5. 计算法兰相对移动位置（单位：mm）
            delta_xyz_mm = np.array(flange_pose[:3]) * 1000
            
            # 6. 计算法兰相对移动姿态（单位：度）
            from scipy.spatial.transform import Rotation as R_scipy
            qw, qx, qy, qz = flange_pose[3], flange_pose[4], flange_pose[5], flange_pose[6]
            rot = R_scipy.from_quat([qx, qy, qz, qw])
            delta_rpy_deg = np.degrees(rot.as_rotvec()).tolist()
            
            logger.info(f"阶段二中心拟合完成 - 法兰偏移: {delta_xyz_mm} mm, {delta_rpy_deg} deg")
            
            return {
                'center_poses': center_poses,           # 各点位中心位姿列表
                'fitted_center': fitted_center,         # 拟合后的综合装配基准中心
                'flange_pose': flange_pose,             # 法兰坐标系下的位姿
                'delta_xyz_mm': delta_xyz_mm.tolist(),  # 法兰相对移动位置（mm）
                'delta_rpy_deg': delta_rpy_deg,         # 法兰相对移动姿态（度）
                'fit_error': fit_result['fit_error'] * 1000  # 拟合误差（mm）
            }, True, "中心拟合成功"
        
        except Exception as e:
            logger.error(f"阶段二中心拟合失败: {e}")
            return None, False, str(e)
    
    def camera_to_flange(self, camera_pose):
        """
        相机坐标系→法兰坐标系 位姿转换
        
        参数：
            camera_pose: 相机坐标系中的位姿 [x, y, z, qw, qx, qy, qz]
        
        返回：
            list: 法兰坐标系中的位姿，失败返回None
        """
        try:
            return transform_pose(camera_pose, self.T_flange_cam)
        except Exception as e:
            logger.error(f"相机→法兰坐标转换失败: {e}")
            return None
    
    def validate_vision_data(self, vision_data, min_required=4):
        """
        验证视觉数据有效性（封装math_utils中的验证函数）
        
        参数：
            vision_data: 视觉检测数据
            min_required: 最小有效数据数量
        
        返回：
            tuple: (有效数据列表, 是否有效, 消息)
        """
        return validate_vision_data(vision_data, min_required)