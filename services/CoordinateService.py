#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import json
import numpy as np
from utils.config import Config
from utils.logger import Logger
from utils.math_utils import (
    get_transform_matrix,
    least_squares_fit_pro,
    validate_vision_data,
    calculate_workpiece_orientation,
    calculate_point_center_pose,
    transform_pose,
    rotation_matrix_to_euler_deg,
    calculate_relative_transform,
    HIKPose_to_homogenous_matrix,
    UR5Pose_to_homogenous_matrix,
    quat_qwxyz_to_ur_rotvec,
    offset_in_local_z_quat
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
        #增加logger，将T_flange_cam输出到logger.info，记录为TPC矩阵
        logger.info(f"TPC矩阵: \n{self.T_flange_cam}")
    
        logger.info("坐标转换服务初始化完成")
    
    def phase_one_alignment(self, vision_data, flange_pose_dict):
        """
        阶段一：4孔姿态对齐算法
        通过4个特征孔的视觉检测数据，计算工件的中心位置和姿态，
        并将其转换到法兰坐标系，计算法兰需要移动的相对变换

        参数：
            vision_data: 单个采集工位的视觉检测数据列表，每组数据为 [x, y, z, qw, qx, qy, qz]
                        单位：位置(m)，四元数(无量纲)
                        要求4组有效数据
            flange_pose_dict: 当前法兰位姿（dict格式 {"x","y","z","rx","ry","rz"}，单位 mm/deg）
                              来自机械臂实时读取，用于将位姿转换到机器人基坐标系

        返回：
            dict: 包含以下字段（所有字段均为list格式）
                center_pose: 4孔中心位姿（相机坐标系），格式 [x, y, z, qw, qx, qy, qz]
                flange_pose: 法兰坐标系下的位姿，格式 [x, y, z, qw, qx, qy, qz]
                →需要使用的delta_pose: 法兰需要调整的相对姿态偏差，格式 [rx, ry, rz]，单位：度
                base_pose: 机器人基坐标系下的位姿，格式 [x, y, z, qw, qx, qy, qz]
            bool: 是否成功
            str: 消息
        """
        try:
            # 1. 数据有效性验证：检查数据格式、数量、四元数归一化等
            #    返回：(有效数据列表list, 是否有效bool, 消息str)
            valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
            if not is_valid:
                logger.error(f"阶段一数据验证失败: {msg}")
                return None, False, msg

#2-4是为了兼容UR5之前的相对位姿的程序而建立；系统层面来看，只需要5即可
            # 2. 计算4孔中心点的位姿（平均位置 + 平均四元数）
            #    通过对4个特征孔的检测数据求平均，得到工件的中心位置和综合姿态
            #    返回：list [x, y, z, qw, qx, qy, qz]（相机坐标系）
            center_pose = calculate_point_center_pose(vision_data)
            print(f'【相机坐标系的4孔中心位姿】: \n{center_pose}')

            # 3. 将相机坐标系中的位姿转换到法兰坐标系
            #    适配UR5程序的法兰相对移动：保留 flange_pose 用于计算 delta_pose
            #    返回：list [x, y, z, qw, qx, qy, qz]（法兰坐标系）
            flange_pose = transform_pose(center_pose, self.T_flange_cam)
            logger.info(f"【阶段一姿态对齐完成 - 法兰坐标系的位姿】: \n{flange_pose}")

            # 4. 计算当前法兰需要移动的相对变换偏差delta_T
            #    返回：(delta_xyz_mm list [tx, ty, tz], delta_rpy_deg list [rx, ry, rz])
            delta_xyz_mm, delta_rpy_deg = calculate_relative_transform(flange_pose)
            logger.info(f"【阶段一姿态对齐，法兰需要调整的相对姿态偏差】: \n{delta_rpy_deg}")

            # 5. 将相机坐标系位姿转换到机器人基坐标系（相机→法兰→基座）
            base_pose = self.camera_to_base(vision_data, flange_pose_dict)
            base_pose = quat_qwxyz_to_ur_rotvec(base_pose)  #转为UR5程序的旋转向量
            logger.info(f"【阶段一姿态对齐完成 - 机器人基坐标系位姿】: \n{base_pose}")

            return {
                'center_pose': center_pose,           # 4孔中心位姿（相机坐标系）
                'flange_pose': flange_pose,            # 法兰坐标系下的位姿（适配UR5程序的法兰相对移动）
                'delta_pose': delta_rpy_deg,          # 法兰需要调整的相对姿态偏差（度）
                'base_pose': base_pose                 # 机器人基坐标系下的位姿
            }, True, "姿态对齐成功"

        except Exception as e:
            logger.error(f"阶段一姿态对齐失败: {e}")
            return None, False, str(e)
    
    def phase_two_fitting(self, vision_data_list, flange_pose_list):
        """
        阶段二：多点中心拟合算法
        通过4/2个点位的视觉检测数据，拟合综合装配基准中心

        参数：
            vision_data_list: 视觉检测数据列表的列表，每个点位一组检测数据
            flange_pose_list: 每个采集点对应的法兰位姿列表（dict格式 {"x","y","z","rx","ry","rz"}）
                              与 vision_data_list 一一对应，用于将各点位转换到机器人基坐标系

        返回：
            dict: 包含拟合中心（机器人基坐标系）、拟合误差
            bool: 是否成功
            str: 消息
        """
        try:
            # 存储每个点位转换到机器人基坐标系的位姿
            base_poses = []

            # 1. 遍历每个点位，将相机坐标系位姿转换到机器人基坐标系
            #    内部按 len(vision_data) 自动兼容 4孔/2孔中心计算
            for idx, (vision_data, flange_pose_dict) in enumerate(zip(vision_data_list, flange_pose_list)):
                valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=2)
                if not is_valid:
                    logger.warning(f"点位{idx+1}数据验证失败: {msg}")
                    continue

                base_pose = self.camera_to_base(vision_data, flange_pose_dict)
                base_poses.append(base_pose)
                logger.info(f"点位{idx+1}基坐标系位姿计算完成:{base_pose}")
            logger.debug(f"拟合的各工位综合中心位姿列表(base)：\n{base_poses}")
            # 2. 检查有效基坐标系位姿数量，至少需要2个

            if len(base_poses) < 2:
                return None, False, f"有效基坐标系位姿不足，需至少2个，实际{len(base_poses)}个"

            # 3. 使用最小二乘法拟合综合装配基准中心（机器人基坐标系下）
            #    拟合后的数据即为机器人基坐标系位姿，无需进行相对移动位姿计算
            fit_result = least_squares_fit_pro(base_poses)
            fitted_center = offset_in_local_z_quat(fit_result['fitted_center'],-0.15)
   
            logger.info(f"【阶段二中心拟合完成 - 拟合中心(机器人基坐标系)】: \n{np.array(fitted_center).tolist()}")

            return {
                'fitted_center': fitted_center,                 # 拟合后的综合装配基准中心（机器人基坐标系）
                'fit_error': fit_result['fit_error'] * 1000     # 拟合误差（mm）
            }, True, "中心拟合成功"

        except Exception as e:
            logger.error(f"阶段二中心拟合失败: {e}")
            return None, False, str(e)

    def _load_flange_pose(self):
        """
        读取机器人法兰位姿 JSON 文件（固定路径 Config.FLANGE_POSE_FILE）

        文件内容为 dict 格式：{"x","y","z","rx","ry","rz"}，单位：mm 和 deg
        由机械臂控制系统在每次采集时写入，本方法读取后直接返回 dict

        返回：
            dict: 法兰位姿字典 {"x","y","z","rx","ry","rz"}
        """
        try:
            with open(Config.FLANGE_POSE_FILE, 'r') as f:
                flange_pose_dict = json.load(f)
            logger.info(f"读取法兰位姿文件: {Config.FLANGE_POSE_FILE}，内容: {flange_pose_dict}")
            return flange_pose_dict
        except Exception as e:
            logger.error(f"读取法兰位姿文件失败: {e}")
            raise

    def camera_to_base(self, vision_data, flange_pose_dict):
        """
        相机坐标系 → 法兰坐标系 → 机器人基坐标系 完整链路位姿转换

        参数：
            vision_data: 视觉检测数据列表，每组数据为 [x, y, z, qw, qx, qy, qz]
                         内部按 len(vision_data) 自动兼容：
                         - len==4：4孔中心拟合（阶段一）
                         - len==2：2孔中心拟合（阶段二每个采集点）
            flange_pose_dict: 当前法兰位姿（dict格式 {"x","y","z","rx","ry","rz"}，单位 mm/deg）
                              来自机械臂实时读取

        返回：
            list: 机器人基坐标系下的位姿 [x, y, z, qw, qx, qy, qz]
                  前3个元素：位置坐标（单位：米(m)）
                  后4个元素：四元数（无量纲，已归一化）

        转换链路：
            1. center_pose（相机系）→ flange_pose（法兰系）：transform_pose(center_pose, T_flange_cam)
            2. flange_pose（法兰系）→ base_pose（基座系）：transform_pose(flange_pose, T_base_flange)
               其中 T_base_flange 来自 HIKPose_to_homogenous_matrix(flange_pose_dict)
        """
        # 1. 计算中心位姿（相机坐标系）—— 内部按 len() 兼容 4孔/2孔
        center_pose = calculate_point_center_pose(vision_data)
        logger.debug(f"camera_to_base中第一步拟合中心位姿: \n{center_pose}")

        # 2. 相机坐标系 → 法兰坐标系
        flange_pose = transform_pose(center_pose, self.T_flange_cam)
        logger.debug(f"camera_to_base中第二步转换为法兰位姿: \n{flange_pose}")

        # 3. 法兰坐标系 → 机器人基坐标系
        # flange_pose 已是法兰系下的位姿，直接左乘 T_base_flange 即可
        # T_base_flange, _, _ = HIKPose_to_homogenous_matrix(flange_pose_dict)
        # 采用UR5的T_base_flange矩阵
        # 注意：UR5的T_base_flange矩阵与HIKPose_to_homogenous_matrix返回的矩阵不同，需要手动调整
        T_base_flange, _, _ = UR5Pose_to_homogenous_matrix(flange_pose_dict)
        logger.debug(f"camera_to_base中TCP的齐次变换矩阵: \n{T_base_flange}")

        base_pose = transform_pose(flange_pose, T_base_flange)
        logger.info(f"transform_pose 输出 base_pose(米+四元数): {base_pose}")
        logger.debug(f"camera_to_base中第三步转换为机器人基坐标系位姿: \n{base_pose}")

        return base_pose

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