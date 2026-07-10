#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
from scipy.spatial.transform import Rotation as R
from utils.logger import Logger


logger = Logger()


def get_transform_matrix(pose_data):
    """
    从位姿数据构建4x4变换矩阵
    
    参数：
        pose_data: 位姿数据列表 [x, y, z, qw, qx, qy, qz]
                   位置单位：米(m)，四元数顺序：qw(实部), qx, qy, qz(虚部)
    
    返回：
        tuple: (变换矩阵T, 旋转矩阵R, 平移向量t)
    """
    # 提取平移向量（位置部分）
    q = np.array(pose_data[3:])
    q_normalized = q / np.linalg.norm(q)
    #使用变量重新组合为列表，包含平移和四元数的归一化值；最后return变量
    pose = pose_data[:3] + q_normalized.tolist()
    t = np.array(pose_data[0:3])
    
    # 提取四元数，注意scipy的四元数顺序是 [qx, qy, qz, qw]
    qw, qx, qy, qz = pose[3], pose[4], pose[5], pose[6]
    
    # 从四元数构建旋转矩阵
    rot = R.from_quat([qx, qy, qz, qw])
    R_matrix = rot.as_matrix()
    
    # 构建4x4齐次变换矩阵
    # 结构：[R | t]
    #       [0 | 1]
    T = np.eye(4)
    T[0:3, 0:3] = R_matrix
    T[0:3, 3] = t
    
    return T, R_matrix, t


def validate_vision_data(vision_data, min_required=4):
    """
    验证视觉检测数据的有效性
    
    参数：
        vision_data: 视觉检测数据列表
        min_required: 最小有效数据数量，默认4（阶段一需要4个特征孔）
    
    返回：
        tuple: (有效数据列表, 是否有效, 消息)
    """
    # 检查数据是否为空
    if vision_data is None or len(vision_data) == 0:
        return [], False, "视觉数据为空"
    
    # 存储验证通过的数据
    valid_data = []
    
    # 遍历每组数据进行验证
    for idx, item in enumerate(vision_data):
        # 跳过null数据
        if item is None:
            logger.warning(f"第{idx+1}组数据为null，已跳过")
            continue
        
        # 检查数据格式：必须是列表或数组，长度必须为7（3位置+4四元数）
        if not isinstance(item, (list, np.ndarray)) or len(item) != 7:
            logger.warning(f"第{idx+1}组数据格式错误，已跳过")
            continue
        
        # 提取位置和四元数
        position = np.array(item[:3])
        quaternion = np.array(item[3:])
        
        # 检查位置是否包含NaN或无穷大
        if np.any(np.isnan(position)) or np.any(np.isinf(position)):
            logger.warning(f"第{idx+1}组数据位置异常，已跳过")
            continue
        
        # 检查四元数是否为单位四元数，若非单位则归一化
        quat_norm = np.linalg.norm(quaternion)
        if not np.isclose(quat_norm, 1.0, atol=0.01):
            quaternion = quaternion / quat_norm
            logger.info(f"第{idx+1}组数据四元数已归一化")
        
        # 验证通过，添加到有效数据列表
        valid_data.append(item)
    
    # 检查有效数据数量是否满足要求
    if len(valid_data) < min_required:
        return valid_data, False, f"有效数据不足，需{min_required}组，实际{len(valid_data)}组"
    
    return valid_data, True, "数据有效"


def average_quaternions(quaternions):
    """
    稳健的四元数平均方法
    
    参数：
        quaternions: 四元数列表，每个四元数格式为 [qw, qx, qy, qz]
    
    返回：
        np.ndarray: 平均后的四元数 [qw, qx, qy, qz]
    
    算法原理：
        1. 将所有四元数转换为旋转矩阵
        2. 对旋转矩阵进行简单平均
        3. 使用SVD分解正交化（确保结果为有效旋转矩阵）
        4. 确保行列式为+1（右旋）
        5. 转换回四元数
        
        优点：避免四元数符号歧义问题（q和-q表示同一旋转）
              在旋转矩阵空间中进行平均更具几何意义
              数值稳定性好
    """
    n = len(quaternions)
    if n == 0:
        return np.array([1, 0, 0, 0])
    if n == 1:
        return np.array(quaternions[0])
    
    # 1. 将所有四元数转换为旋转矩阵并累加
    R_sum = np.zeros((3, 3))
    for q in quaternions:
        # 四元数格式：[qw, qx, qy, qz]，scipy期望格式：[qx, qy, qz, qw]
        qw, qx, qy, qz = q[0], q[1], q[2], q[3]
        rot = R.from_quat([qx, qy, qz, qw])
        R_sum += rot.as_matrix()
    
    # 2. 计算平均旋转矩阵
    R_avg = R_sum / n
    
    # 3. 使用SVD分解正交化，确保结果为有效旋转矩阵
    U, S, Vt = np.linalg.svd(R_avg)
    R_avg_ortho = U @ Vt
    
    # 4. 确保行列式为+1（右旋旋转，避免镜像）
    if np.linalg.det(R_avg_ortho) < 0:
        U[:, -1] = -U[:, -1]
        R_avg_ortho = U @ Vt
    
    # 5. 转换回四元数
    rot_avg = R.from_matrix(R_avg_ortho)
    q_avg = rot_avg.as_quat()  # [qx, qy, qz, qw]
    
    # 返回格式：[qw, qx, qy, qz]
    return np.array([q_avg[3], q_avg[0], q_avg[1], q_avg[2]])


def calculate_workpiece_orientation(vision_data):
    """
    从视觉检测数据中提取工件姿态旋转矩阵
    通过旋转矩阵平均法计算工件的姿态（稳健方法）
    
    参数：
        vision_data: 4组视觉检测数据，每组为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        np.ndarray: 3x3旋转矩阵
    
    算法原理：
        视觉检测数据中每个特征点都包含四元数表示的姿态信息
        使用旋转矩阵平均法计算综合姿态，避免四元数符号歧义问题
    """
    # 1. 数据验证
    valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
    if not is_valid:
        logger.error(f"视觉数据验证失败: {msg}")
        raise ValueError(f"视觉数据验证失败: {msg}")
    
    # 2. 提取所有特征点的四元数
    quaternions = [item[3:] for item in valid_data]
    
    # 3. 使用稳健的旋转矩阵平均法计算平均四元数
    avg_quat = average_quaternions(quaternions)
    
    # 4. 将四元数转换为旋转矩阵
    # 四元数格式：[qw, qx, qy, qz]，scipy期望格式：[qx, qy, qz, qw]
    qw, qx, qy, qz = avg_quat[0], avg_quat[1], avg_quat[2], avg_quat[3]
    rot = R.from_quat([qx, qy, qz, qw])
    R_matrix = rot.as_matrix()
    
    return R_matrix


def calculate_point_center_pose(vision_data):
    """
    计算多个特征点的中心点位姿
    位置：所有点的平均位置
    姿态：所有四元数的平均（归一化后）
    
    参数：
        vision_data: 多组视觉检测数据，每组为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        list: 中心点位姿 [x, y, z, qw, qx, qy, qz]
    """
    # 1. 数据验证
    valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=2)
    if not is_valid:
        logger.error(f"视觉数据验证失败: {msg}")
        raise ValueError(f"视觉数据验证失败: {msg}")
    
    # 2. 提取所有点的位置和四元数
    positions = np.array([item[:3] for item in valid_data])
    quaternions = np.array([item[3:] for item in valid_data])
    
    # 3. 计算平均位置
    center_pos = np.mean(positions, axis=0)
    
    # 4. 计算平均四元数（简单平均后归一化）
    avg_quat = np.mean(quaternions, axis=0)
    avg_quat_norm = np.linalg.norm(avg_quat)
    
    # 处理平均四元数为零向量的特殊情况
    if avg_quat_norm < 1e-10:
        avg_quat = np.array([1, 0, 0, 0])  # 默认单位四元数（无旋转）
    else:
        avg_quat = avg_quat / avg_quat_norm
    
    # 5. 合并位置和四元数，返回中心点位姿
    return np.concatenate([center_pos, avg_quat]).tolist()


def least_squares_fit(center_poses):
    """
    使用最小二乘法拟合综合装配基准中心
    通过计算多个点位中心的主方向，将所有点投影到主方向上，取中点作为拟合中心
    
    参数：
        center_poses: 多个点位的中心位姿列表，每个元素为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        dict: 包含拟合结果的字典
    
    算法原理：
        1. 计算所有中心点的均值
        2. 计算协方差矩阵
        3. 对协方差矩阵进行特征值分解，找到主方向（最大特征值对应的特征向量）
        4. 将所有点投影到主方向上
        5. 取投影的最小点和最大点的中点作为拟合中心
        6. 根据主方向构建姿态矩阵
    """
    # 1. 检查输入数据数量
    if len(center_poses) < 2:
        raise ValueError("至少需要2个中心位姿进行拟合")
    
    # 2. 提取所有中心点的位置坐标
    poses = np.array(center_poses)
    positions = poses[:, :3]
    
    n = len(positions)
    
    # 3. 计算均值点（所有点的几何中心）
    mean_point = np.mean(positions, axis=0)
    
    # 4. 计算中心化后的点集（每个点减去均值点）
    centered_points = positions - mean_point
    
    # 5. 计算协方差矩阵
    covariance_matrix = centered_points.T @ centered_points / (n - 1)
    
    # 6. 特征值分解，找到主方向
    eigenvalues, eigenvectors = np.linalg.eigh(covariance_matrix)
    
    # 最大特征值对应的特征向量即为数据分布的主方向
    max_eigenvalue_idx = np.argmax(eigenvalues)
    direction_vector = eigenvectors[:, max_eigenvalue_idx]
    direction_vector = direction_vector / np.linalg.norm(direction_vector)
    
    # 7. 将所有点投影到主方向上
    projections = []
    for point in positions:
        vector = point - mean_point
        projection_length = np.dot(vector, direction_vector)
        projected_point = mean_point + projection_length * direction_vector
        projections.append(projected_point)
    
    projections = np.array(projections)
    
    # 8. 找到投影点的最小和最大位置
    min_proj = np.min(projections @ direction_vector)
    max_proj = np.max(projections @ direction_vector)
    
    # 9. 计算拟合中心位置（投影中点）
    fitted_center_pos = mean_point + (min_proj + max_proj) / 2 * direction_vector
    
    # 10. 构建拟合中心的姿态矩阵
    # X轴：沿主方向
    x_axis = direction_vector
    
    # Y轴：垂直于X轴和世界坐标系Z轴（避免万向锁问题）
    if np.abs(np.dot(x_axis, np.array([0, 0, 1]))) > 0.99:
        # 如果X轴接近世界Z轴，使用世界X轴作为参考
        y_axis = np.array([1, 0, 0])
    else:
        # 否则使用世界Z轴与X轴的叉积
        y_axis = np.cross(np.array([0, 0, 1]), x_axis)
    
    y_axis = y_axis / np.linalg.norm(y_axis)
    
    # Z轴：X轴与Y轴的叉积
    z_axis = np.cross(x_axis, y_axis)
    z_axis = z_axis / np.linalg.norm(z_axis)
    
    # 构建旋转矩阵
    R_mat = np.column_stack([x_axis, y_axis, z_axis])
    
    # 转换为四元数
    rot = R.from_matrix(R_mat)
    quat = rot.as_quat()
    qw, qx, qy, qz = quat[3], quat[0], quat[1], quat[2]
    
    # 11. 计算拟合误差（所有点到投影线的平均距离）
    distances = []
    for point, proj in zip(positions, projections):
        dist = np.linalg.norm(point - proj)
        distances.append(dist)
    
    fit_error = np.mean(distances)
    
    # 12. 返回拟合结果
    return {
        'fitted_center': [fitted_center_pos[0], fitted_center_pos[1], fitted_center_pos[2], qw, qx, qy, qz],
        'fit_error': fit_error,                    # 拟合误差（米）
        'centers': center_poses,                   # 输入的中心点列表
        'projections': [p.tolist() for p in projections],  # 投影点列表
        'direction_vector': direction_vector.tolist()      # 主方向向量
    }


def transform_pose(camera_pose, T_flange_cam):
    """
    位姿坐标转换：相机坐标系 → 法兰坐标系
    
    参数：
        camera_pose: 相机坐标系中的位姿 [x, y, z, qw, qx, qy, qz]
        T_flange_cam: 相机到法兰的变换矩阵（4x4）
    
    返回：
        list: 法兰坐标系中的位姿 [x, y, z, qw, qx, qy, qz]
    
    转换公式：
        位置：P_flange = T_flange_cam * P_camera（齐次坐标变换）
        姿态：R_flange = R_flange_cam * R_camera（旋转矩阵相乘）
    """
    # 1. 提取相机坐标系中的位置（米）
    A_pos_m = np.array(camera_pose[0:3])
    
    # 2. 转换为齐次坐标（添加齐次分量1）
    A_pos_homo = np.append(A_pos_m, 1.0)
    
    # 3. 使用变换矩阵计算法兰坐标系中的位置
    B_pos_m = np.dot(T_flange_cam, A_pos_homo)[0:3]
    
    # 4. 提取相机坐标系中的四元数
    qw_a, qx_a, qy_a, qz_a = camera_pose[3], camera_pose[4], camera_pose[5], camera_pose[6]
    
    # 5. 将四元数转换为旋转矩阵对象
    R_A = R.from_quat([qx_a, qy_a, qz_a, qw_a])
    
    # 6. 提取变换矩阵中的旋转部分（相机到法兰的旋转）
    R_CF = T_flange_cam[0:3, 0:3]
    R_CF_obj = R.from_matrix(R_CF)
    
    # 7. 计算法兰坐标系中的旋转（旋转矩阵相乘）
    # R_flange = R_flange_cam * R_camera
    R_B = R_CF_obj * R_A
    
    # 8. 将旋转矩阵转换回四元数
    B_quat_scipy = R_B.as_quat()
    qx_b, qy_b, qz_b, qw_b = B_quat_scipy[0], B_quat_scipy[1], B_quat_scipy[2], B_quat_scipy[3]
    
    # 9. 构建法兰坐标系中的位姿
    B_pose = [
        B_pos_m[0], B_pos_m[1], B_pos_m[2],
        qw_b, qx_b, qy_b, qz_b
    ]
    
    return B_pose


def rotation_matrix_to_euler_deg(R_matrix):
    """
    将旋转矩阵转换为欧拉角（单位：度）
    
    参数：
        R_matrix: 3x3旋转矩阵
    
    返回：
        list: 欧拉角 [rx, ry, rz]（度），旋转顺序：XYZ
    """
    rot = R.from_matrix(R_matrix)
    euler_deg = np.degrees(rot.as_euler('xyz'))
    return euler_deg.tolist()