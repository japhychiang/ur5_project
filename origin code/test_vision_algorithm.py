#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import json
import sys
from scipy.spatial.transform import Rotation as R

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import vision_to_robot as v2r


def validate_vision_data(vision_data, min_required=4):
    if vision_data is None or len(vision_data) == 0:
        return [], False, "视觉数据为空"
    
    valid_data = []
    for idx, item in enumerate(vision_data):
        if item is None:
            print(f"[警告] 第{idx+1}组数据为null，已跳过")
            continue
        
        if not isinstance(item, (list, np.ndarray)) or len(item) != 7:
            print(f"[警告] 第{idx+1}组数据格式错误，已跳过")
            continue
        
        position = np.array(item[:3])
        quaternion = np.array(item[3:])
        
        if np.any(np.isnan(position)) or np.any(np.isinf(position)):
            print(f"[警告] 第{idx+1}组数据位置异常，已跳过")
            continue
        
        quat_norm = np.linalg.norm(quaternion)
        if not np.isclose(quat_norm, 1.0, atol=0.01):
            quaternion = quaternion / quat_norm
            print(f"[提示] 第{idx+1}组数据四元数已归一化")
        
        valid_data.append(item)
    
    if len(valid_data) < min_required:
        return valid_data, False, f"有效数据不足，需{min_required}组，实际{len(valid_data)}组"
    
    return valid_data, True, "数据有效"


def calculate_workpiece_orientation(vision_data):
    valid_data, is_valid, msg = validate_vision_data(vision_data, min_required=4)
    if not is_valid:
        print(f"[错误] 视觉数据验证失败: {msg}")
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
        print(f"[错误] 视觉数据验证失败: {msg}")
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
    quaternions = poses[:, 3:]
    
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


def rotation_matrix_to_euler_deg(R_matrix):
    rot = R.from_matrix(R_matrix)
    euler_deg = np.degrees(rot.as_euler('xyz'))
    return euler_deg.tolist()


def test_phase_one():
    print("=" * 70)
    print("阶段一：姿态对齐测试")
    print("=" * 70)
    
    phase_one_input = [
        [-0.13504685391910873, 0.008649634041546304, 0.3848422472875978,
         -0.7563530490413406, -0.07082137722655597, 0.037592902319017046, 0.6492312156919398],
        [-0.14626140223969109, 0.08074700461456963, 0.3871389755752013,
         -0.7563530490413406, -0.07082137722655597, 0.037592902319017046, 0.6492312156919398],
        [-0.06374144890245237, 0.019378608142417274, 0.3962189000717756,
         -0.7563530490413406, -0.07082137722655597, 0.037592902319017046, 0.6492312156919398],
        [-0.07495331587601449, 0.09147702942874456, 0.3984978433458326,
         -0.7563530490413406, -0.07082137722655597, 0.037592902319017046, 0.6492312156919398]
    ]
    
    expected_center = [
        -0.10500075523431668,
        0.05006306905681944,
        0.3916744915701018,
        -0.7563530490413406,
        -0.07082137722655597,
        0.037592902319017046,
        0.6492312156919398
    ]
    
    expected_orientation_deg = [8.641, 1.053, 8.684]
    
    print("\n[1] 输入数据（4组孔位）:")
    for i, item in enumerate(phase_one_input):
        print(f"  孔{i+1}: pos=[{item[0]:.6f}, {item[1]:.6f}, {item[2]:.6f}], quat=[{item[3]:.6f}, {item[4]:.6f}, {item[5]:.6f}, {item[6]:.6f}]")
    
    print("\n[2] 数据有效性验证:")
    valid_data, is_valid, msg = validate_vision_data(phase_one_input, min_required=4)
    print(f"  验证结果: {'通过' if is_valid else '失败'}")
    print(f"  有效数据组数: {len(valid_data)}")
    print(f"  验证信息: {msg}")
    
    print("\n[3] 计算4孔中心位姿:")
    center_pose = calculate_point_center_pose(phase_one_input)
    print(f"  计算结果: pos=[{center_pose[0]:.12f}, {center_pose[1]:.12f}, {center_pose[2]:.12f}], quat=[{center_pose[3]:.12f}, {center_pose[4]:.12f}, {center_pose[5]:.12f}, {center_pose[6]:.12f}]")
    
    pos_diff = np.abs(np.array(center_pose[:3]) - np.array(expected_center[:3])) * 1000
    quat_diff = np.abs(np.array(center_pose[3:]) - np.array(expected_center[3:]))
    print(f"  与预期中心位置偏差 (mm): [{pos_diff[0]:.6f}, {pos_diff[1]:.6f}, {pos_diff[2]:.6f}]")
    print(f"  与预期四元数偏差: [{quat_diff[0]:.6f}, {quat_diff[1]:.6f}, {quat_diff[2]:.6f}, {quat_diff[3]:.6f}]")
    
    print("\n[4] 计算工件坐标系姿态（旋转矩阵）:")
    R_matrix = calculate_workpiece_orientation(phase_one_input)
    print(f"  旋转矩阵:\n{R_matrix}")
    
    euler_deg = rotation_matrix_to_euler_deg(R_matrix)
    print(f"  欧拉角 (deg): [{euler_deg[0]:.3f}°, {euler_deg[1]:.3f}°, {euler_deg[2]:.3f}°]")
    
    orient_diff = np.abs(np.array(euler_deg) - np.array(expected_orientation_deg))
    print(f"  与预期姿态偏差 (deg): [{orient_diff[0]:.3f}°, {orient_diff[1]:.3f}°, {orient_diff[2]:.3f}°]")
    
    print("\n[5] 阶段一调整位姿（位置设为0）:")
    adjust_pose = [0.0, 0.0, 0.0, center_pose[3], center_pose[4], center_pose[5], center_pose[6]]
    print(f"  调整位姿: [{adjust_pose[0]:.3f}, {adjust_pose[1]:.3f}, {adjust_pose[2]:.3f}, {euler_deg[0]:.3f}°, {euler_deg[1]:.3f}°, {euler_deg[2]:.3f}°]")
    
    print("\n" + "-" * 70)
    if np.all(pos_diff < 0.001) and np.all(orient_diff < 0.1):
        print("✓ 阶段一测试通过")
    else:
        print("✗ 阶段一测试未通过")
    print("-" * 70)


def test_phase_two():
    print("\n" + "=" * 70)
    print("阶段二：多点中心拟合测试")
    print("=" * 70)
    
    phase_two_input = [
        [-0.07734522451899777, 0.026719122812817346, 0.3966800247175747,
         0.7075207624899835, 0.010141300314396761, 0.009856298941535967, -0.7065510441892481],
        [-0.07744569705698001, 0.0996931667956496, 0.3986274144929383,
         0.7075207624899835, 0.010141300314396761, 0.009856298941535967, -0.7065510441892481],
        [-0.004345336904927319, 0.026816100004920344, 0.3968065878869759,
         0.7075207624899835, 0.010141300314396761, 0.009856298941535967, -0.7065510441892481],
        [-0.00444571042273266, 0.09979744319355836, 0.3984959606786566,
         0.7075207624899835, 0.010141300314396761, 0.009856298941535967, -0.7065510441892481]
    ]
    
    expected_center = [
        -0.04089549222590944,
        0.06325645820173642,
        0.39765249694403637,
        0.7075207624899835,
        0.010141300314396761,
        0.009856298941535967,
        -0.7065510441892481
    ]
    
    expected_flange_offset = [44.044, 0.261, 331.225, -0.014, -0.023, -0.059]
    
    print("\n[1] 输入数据（4组孔位，模拟单个点位）:")
    for i, item in enumerate(phase_two_input):
        print(f"  孔{i+1}: pos=[{item[0]:.6f}, {item[1]:.6f}, {item[2]:.6f}], quat=[{item[3]:.6f}, {item[4]:.6f}, {item[5]:.6f}, {item[6]:.6f}]")
    
    print("\n[2] 数据有效性验证:")
    valid_data, is_valid, msg = validate_vision_data(phase_two_input, min_required=2)
    print(f"  验证结果: {'通过' if is_valid else '失败'}")
    print(f"  有效数据组数: {len(valid_data)}")
    print(f"  验证信息: {msg}")
    
    print("\n[3] 计算单点位中心位姿:")
    center_pose = calculate_point_center_pose(phase_two_input)
    print(f"  计算结果: pos=[{center_pose[0]:.12f}, {center_pose[1]:.12f}, {center_pose[2]:.12f}], quat=[{center_pose[3]:.12f}, {center_pose[4]:.12f}, {center_pose[5]:.12f}, {center_pose[6]:.12f}]")
    
    pos_diff = np.abs(np.array(center_pose[:3]) - np.array(expected_center[:3])) * 1000
    quat_diff = np.abs(np.array(center_pose[3:]) - np.array(expected_center[3:]))
    print(f"  与预期中心位置偏差 (mm): [{pos_diff[0]:.6f}, {pos_diff[1]:.6f}, {pos_diff[2]:.6f}]")
    print(f"  与预期四元数偏差: [{quat_diff[0]:.6f}, {quat_diff[1]:.6f}, {quat_diff[2]:.6f}, {quat_diff[3]:.6f}]")
    
    print("\n[4] 模拟4个点位（重复同一中心位姿4次）:")
    center_poses = [center_pose] * 4
    for i, pose in enumerate(center_poses):
        print(f"  点位{i+1}: pos=[{pose[0]:.6f}, {pose[1]:.6f}, {pose[2]:.6f}]")
    
    print("\n[5] 最小二乘拟合4个中心位姿:")
    fit_result = least_squares_fit(center_poses)
    fitted_center = fit_result['fitted_center']
    print(f"  拟合中心: pos=[{fitted_center[0]:.12f}, {fitted_center[1]:.12f}, {fitted_center[2]:.12f}], quat=[{fitted_center[3]:.12f}, {fitted_center[4]:.12f}, {fitted_center[5]:.12f}, {fitted_center[6]:.12f}]")
    print(f"  拟合误差: {fit_result['fit_error'] * 1000:.6f} mm")
    
    print("\n[6] 坐标转换（相机→法兰）:")
    camera_to_flange_pose = v2r.get_static_camera_to_flange_pose()
    T_CF, _, _ = v2r.get_transform_matrix(camera_to_flange_pose)
    print(f"  手眼标定外参: pos=[{camera_to_flange_pose[0]:.6f}, {camera_to_flange_pose[1]:.6f}, {camera_to_flange_pose[2]:.6f}]")
    
    B_vector = v2r.transform_pose(fitted_center, T_CF)
    print(f"  法兰坐标系下位姿: pos=[{B_vector[0]:.6f}, {B_vector[1]:.6f}, {B_vector[2]:.6f}]")
    
    print("\n[7] 计算法兰相对移动位置:")
    delta_xyz_mm, delta_rpy_deg = v2r.calculate_delta_T(B_vector)
    
    offset_diff_pos = np.abs(np.array(delta_xyz_mm) - np.array(expected_flange_offset[:3]))
    offset_diff_rot = np.abs(np.array(delta_rpy_deg) - np.array(expected_flange_offset[3:]))
    print(f"  计算结果 (mm, deg): [{delta_xyz_mm[0]:.3f}, {delta_xyz_mm[1]:.3f}, {delta_xyz_mm[2]:.3f}, {delta_rpy_deg[0]:.3f}°, {delta_rpy_deg[1]:.3f}°, {delta_rpy_deg[2]:.3f}°]")
    print(f"  预期结果 (mm, deg): [{expected_flange_offset[0]:.3f}, {expected_flange_offset[1]:.3f}, {expected_flange_offset[2]:.3f}, {expected_flange_offset[3]:.3f}°, {expected_flange_offset[4]:.3f}°, {expected_flange_offset[5]:.3f}°]")
    print(f"  位置偏差 (mm): [{offset_diff_pos[0]:.3f}, {offset_diff_pos[1]:.3f}, {offset_diff_pos[2]:.3f}]")
    print(f"  姿态偏差 (deg): [{offset_diff_rot[0]:.3f}, {offset_diff_rot[1]:.3f}, {offset_diff_rot[2]:.3f}]")
    
    print("\n" + "-" * 70)
    if np.all(pos_diff < 0.001) and np.all(offset_diff_pos < 1.0) and np.all(offset_diff_rot < 0.1):
        print("✓ 阶段二测试通过")
    else:
        print("✗ 阶段二测试未通过")
    print("-" * 70)


if __name__ == "__main__":
    test_phase_one()
    test_phase_two()
    
    print("\n" + "=" * 70)
    print("所有测试用例执行完成")
    print("=" * 70)