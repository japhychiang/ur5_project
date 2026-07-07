#!/usr/bin/env python3
# -*- coding: utf-8 -*-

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
    def __init__(self):
        self.T_flange_cam, _, _ = get_transform_matrix(Config.CAMERA_TO_FLANGE_POSE)
        logger.info("坐标转换服务初始化完成")
    
    def phase_one_alignment(self, vision_data):
        try:
            valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
            if not is_valid:
                logger.error(f"阶段一数据验证失败: {msg}")
                return None, False, msg
            
            center_pose = calculate_point_center_pose(vision_data)
            
            R_matrix = calculate_workpiece_orientation(vision_data)
            
            euler_deg = rotation_matrix_to_euler_deg(R_matrix)
            
            adjust_pose = [0.0, 0.0, 0.0, center_pose[3], center_pose[4], center_pose[5], center_pose[6]]
            
            flange_pose = transform_pose(adjust_pose, self.T_flange_cam)
            
            logger.info(f"阶段一姿态对齐完成 - 姿态: {euler_deg}")
            
            return {
                'center_pose': center_pose,
                'orientation_euler_deg': euler_deg,
                'adjust_pose': adjust_pose,
                'flange_pose': flange_pose
            }, True, "姿态对齐成功"
        
        except Exception as e:
            logger.error(f"阶段一姿态对齐失败: {e}")
            return None, False, str(e)
    
    def phase_two_fitting(self, vision_data_list):
        try:
            center_poses = []
            
            for idx, vision_data in enumerate(vision_data_list):
                valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=2)
                if not is_valid:
                    logger.warning(f"点位{idx+1}数据验证失败: {msg}")
                    continue
                
                center_pose = calculate_point_center_pose(vision_data)
                center_poses.append(center_pose)
                logger.info(f"点位{idx+1}中心位姿计算完成")
            
            if len(center_poses) < 2:
                return None, False, f"有效中心位姿不足，需至少2个，实际{len(center_poses)}个"
            
            fit_result = least_squares_fit(center_poses)
            
            fitted_center = fit_result['fitted_center']
            
            flange_pose = transform_pose(fitted_center, self.T_flange_cam)
            
            delta_xyz_mm = np.array(flange_pose[:3]) * 1000
            
            from scipy.spatial.transform import Rotation as R_scipy
            qw, qx, qy, qz = flange_pose[3], flange_pose[4], flange_pose[5], flange_pose[6]
            rot = R_scipy.from_quat([qx, qy, qz, qw])
            delta_rpy_deg = np.degrees(rot.as_rotvec()).tolist()
            
            logger.info(f"阶段二中心拟合完成 - 法兰偏移: {delta_xyz_mm} mm, {delta_rpy_deg} deg")
            
            return {
                'center_poses': center_poses,
                'fitted_center': fitted_center,
                'flange_pose': flange_pose,
                'delta_xyz_mm': delta_xyz_mm.tolist(),
                'delta_rpy_deg': delta_rpy_deg,
                'fit_error': fit_result['fit_error'] * 1000
            }, True, "中心拟合成功"
        
        except Exception as e:
            logger.error(f"阶段二中心拟合失败: {e}")
            return None, False, str(e)
    
    def camera_to_flange(self, camera_pose):
        try:
            return transform_pose(camera_pose, self.T_flange_cam)
        except Exception as e:
            logger.error(f"相机→法兰坐标转换失败: {e}")
            return None
    
    def validate_vision_data(self, vision_data, min_required=4):
        return validate_vision_data(vision_data, min_required)