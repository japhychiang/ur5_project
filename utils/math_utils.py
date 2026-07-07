#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
from scipy.spatial.transform import Rotation as R
from utils.logger import Logger


logger = Logger()


def get_transform_matrix(pose_data):
    t = np.array(pose_data[0:3])
    qw, qx, qy, qz = pose_data[3], pose_data[4], pose_data[5], pose_data[6]
    
    rot = R.from_quat([qx, qy, qz, qw])
    R_matrix = rot.as_matrix()
    
    T = np.eye(4)
    T[0:3, 0:3] = R_matrix
    T[0:3, 3] = t
    
    return T, R_matrix, t


def validate_vision_data(vision_data, min_required=4):
    if vision_data is None or len(vision_data) == 0:
        return [], False, "视觉数据为空"
    
    valid_data = []
    for idx, item in enumerate(vision_data):
        if item is None:
            logger.warning(f"第{idx+1}组数据为null，已跳过")
            continue
        
        if not isinstance(item, (list, np.ndarray)) or len(item) != 7:
            logger.warning(f"第{idx+1}组数据格式错误，已跳过")
            continue
        
        position = np.array(item[:3])
        quaternion = np.array(item[3:])
        
        if np.any(np.isnan(position)) or np.any(np.isinf(position)):
            logger.warning(f"第{idx+1}组数据位置异常，已跳过")
            continue
        
        quat_norm = np.linalg.norm(quaternion)
        if not np.isclose(quat_norm, 1.0, atol=0.01):
            quaternion = quaternion / quat_norm
            logger.info(f"第{idx+1}组数据四元数已归一化")
        
        valid_data.append(item)
    
    if len(valid_data) < min_required:
        return valid_data, False, f"有效数据不足，需{min_required}组，实际{len(valid_data)}组"
    
    return valid_data, True, "数据有效"


def calculate_workpiece_orientation(vision_data):
    valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
    if not is_valid:
        logger.error(f"视觉数据验证失败: {msg}")
        raise ValueError(f"视觉数据验证失败: {msg}")
    
    points = np.array([item[:3] for item in valid_data])
    
    P1, P2, P3, P4 = points[0], points[1], points[2], points[3]
    
    edge1 = P2 - P1
    edge2 = P4 - P1
    
    normal = np.cross(edge1, edge2)
    normal_norm = np.linalg.norm(normal)
    
    if normal_norm < 1e-10:
        normal = np.array([0, 0, 1])
    else:
        normal = normal / normal_norm
    
    x_axis = edge1
    x_norm = np.linalg.norm(x_axis)
    if x_norm < 1e-10:
        x_axis = np.array([1, 0, 0])
    else:
        x_axis = x_axis / x_norm
    
    y_axis = np.cross(normal, x_axis)
    y_norm = np.linalg.norm(y_axis)
    if y_norm < 1e-10:
        y_axis = np.array([0, 1, 0])
    else:
        y_axis = y_axis / y_norm
    
    z_axis = np.cross(x_axis, y_axis)
    z_axis = z_axis / np.linalg.norm(z_axis)
    
    R_matrix = np.column_stack([x_axis, y_axis, z_axis])
    
    return R_matrix


def calculate_point_center_pose(vision_data):
    valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=2)
    if not is_valid:
        logger.error(f"视觉数据验证失败: {msg}")
        raise ValueError(f"视觉数据验证失败: {msg}")
    
    positions = np.array([item[:3] for item in valid_data])
    quaternions = np.array([item[3:] for item in valid_data])
    
    center_pos = np.mean(positions, axis=0)
    
    avg_quat = np.mean(quaternions, axis=0)
    avg_quat_norm = np.linalg.norm(avg_quat)
    if avg_quat_norm < 1e-10:
        avg_quat = np.array([1, 0, 0, 0])
    else:
        avg_quat = avg_quat / avg_quat_norm
    
    return np.concatenate([center_pos, avg_quat]).tolist()


def least_squares_fit(center_poses):
    if len(center_poses) < 2:
        raise ValueError("至少需要2个中心位姿进行拟合")
    
    poses = np.array(center_poses)
    positions = poses[:, :3]
    
    n = len(positions)
    
    mean_point = np.mean(positions, axis=0)
    
    centered_points = positions - mean_point
    
    covariance_matrix = centered_points.T @ centered_points / (n - 1)
    
    eigenvalues, eigenvectors = np.linalg.eigh(covariance_matrix)
    
    max_eigenvalue_idx = np.argmax(eigenvalues)
    direction_vector = eigenvectors[:, max_eigenvalue_idx]
    direction_vector = direction_vector / np.linalg.norm(direction_vector)
    
    projections = []
    for point in positions:
        vector = point - mean_point
        projection_length = np.dot(vector, direction_vector)
        projected_point = mean_point + projection_length * direction_vector
        projections.append(projected_point)
    
    projections = np.array(projections)
    
    min_proj = np.min(projections @ direction_vector)
    max_proj = np.max(projections @ direction_vector)
    
    fitted_center_pos = mean_point + (min_proj + max_proj) / 2 * direction_vector
    
    x_axis = direction_vector
    
    if np.abs(np.dot(x_axis, np.array([0, 0, 1]))) > 0.99:
        y_axis = np.array([1, 0, 0])
    else:
        y_axis = np.cross(np.array([0, 0, 1]), x_axis)
    
    y_axis = y_axis / np.linalg.norm(y_axis)
    z_axis = np.cross(x_axis, y_axis)
    z_axis = z_axis / np.linalg.norm(z_axis)
    
    R_mat = np.column_stack([x_axis, y_axis, z_axis])
    
    rot = R.from_matrix(R_mat)
    quat = rot.as_quat()
    qw, qx, qy, qz = quat[3], quat[0], quat[1], quat[2]
    
    distances = []
    for point, proj in zip(positions, projections):
        dist = np.linalg.norm(point - proj)
        distances.append(dist)
    
    fit_error = np.mean(distances)
    
    return {
        'fitted_center': [fitted_center_pos[0], fitted_center_pos[1], fitted_center_pos[2], qw, qx, qy, qz],
        'fit_error': fit_error,
        'centers': center_poses,
        'projections': [p.tolist() for p in projections],
        'direction_vector': direction_vector.tolist()
    }


def transform_pose(camera_pose, T_flange_cam):
    A_pos_m = np.array(camera_pose[0:3])
    A_pos_homo = np.append(A_pos_m, 1.0)
    
    B_pos_m = np.dot(T_flange_cam, A_pos_homo)[0:3]
    
    qw_a, qx_a, qy_a, qz_a = camera_pose[3], camera_pose[4], camera_pose[5], camera_pose[6]
    
    R_A = R.from_quat([qx_a, qy_a, qz_a, qw_a])
    
    R_CF = T_flange_cam[0:3, 0:3]
    R_CF_obj = R.from_matrix(R_CF)
    
    R_B = R_CF_obj * R_A
    
    B_quat_scipy = R_B.as_quat()
    qx_b, qy_b, qz_b, qw_b = B_quat_scipy[0], B_quat_scipy[1], B_quat_scipy[2], B_quat_scipy[3]
    
    B_pose = [
        B_pos_m[0], B_pos_m[1], B_pos_m[2],
        qw_b, qx_b, qy_b, qz_b
    ]
    
    return B_pose


def rotation_matrix_to_euler_deg(R_matrix):
    rot = R.from_matrix(R_matrix)
    euler_deg = np.degrees(rot.as_euler('xyz'))
    return euler_deg.tolist()