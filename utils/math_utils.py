#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import sys
import os
import math

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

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
        vision_data: 视觉检测数据列表，每组数据为 [x, y, z, qw, qx, qy, qz]
        min_required: 最小有效数据数量，默认4（阶段一需要4个特征孔）
    
    返回：
        tuple: (valid_data, is_valid, msg)
            valid_data: 有效数据列表（list格式），每组数据为 [x, y, z, qw, qx, qy, qz]
            is_valid: 是否有效（bool格式）
            msg: 验证结果消息（str格式）
    
    验证规则：
        1. 检查数据是否为空或null
        2. 检查每组数据格式是否正确（长度必须为7）
        3. 检查位置数据是否包含NaN或无穷大
        4. 检查四元数是否为单位四元数，若非单位则自动归一化
        5. 检查有效数据数量是否满足要求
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
        
        # 提取位置和四元数（强制转换为float类型，确保np.isnan能正常处理）
        position = np.array([float(x) for x in item[:3]])
        quaternion = np.array([float(x) for x in item[3:]])
        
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
        list: 中心点位姿 [x, y, z, qw, qx, qy, qz]，所有元素均为float类型
            前3个元素：平均位置坐标（单位：米(m)）
            后4个元素：平均四元数（无量纲，已归一化）
    
    算法步骤：
        1. 验证输入数据有效性（至少需要2组有效数据）
        2. 提取所有点的位置和四元数
        3. 计算位置坐标的平均值
        4. 计算四元数的平均值并归一化
        5. 合并位置和四元数，返回中心点位姿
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


def least_squares_fit_pro(center_poses):
    """
    使用混合高精算法拟合综合装配基准中心（解耦空间直线投影与齐次四元数平均）
    
    参数：
        center_poses: 多个点位的中心位姿列表，每个元素为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        dict: 包含与原程序完全一致的拟合结果字典
    """
    # 1. 严格输入检查
    n = len(center_poses)
    if n < 2:
        raise ValueError("至少需要2个中心位姿进行拟合")
    
    # 2. 提取数据
    poses = np.array(center_poses)
    positions = poses[:, :3]   # 提取 XYZ
    quats = poses[:, 3:7]     # 提取 qw, qx, qy, qz
    
    # 3. 计算全局均值点（作为更抗噪的空间理想中心）
    mean_point = np.mean(positions, axis=0)
    
    # 4. 计算中心化后的点集
    centered_points = positions - mean_point
    
    # 5. 健壮的空间直线主方向求解（采用奇异值分解 SVD，规避退化风险）
    # 当点完全重合时，SVD 仍能稳定返回正交基，配合后面的四元数平均实现完美容错
    _, _, Vt = np.linalg.svd(centered_points)
    direction_vector = Vt[0, :]
    direction_vector = direction_vector / np.linalg.norm(direction_vector)
    
    # 6. 将所有点投影到主方向上
    projections = []
    for point in positions:
        vector = point - mean_point
        projection_length = np.dot(vector, direction_vector)
        projected_point = mean_point + projection_length * direction_vector
        projections.append(projected_point)
    projections = np.array(projections)
    
    # 7. 姿态拟合：基于 4x4 矩阵的特征值四元数平均法 (Muller Method)
    # 不再抛弃原始姿态，而是计算这组四元数在旋转空间内的数学期望值
    M = np.zeros((4, 4))
    for q in quats:
        q_col = q.reshape(4, 1)
        M += q_col @ q_col.T
    
    eigenvalues, eigenvectors = np.linalg.eigh(M)
    best_quat = eigenvectors[:, np.argmax(eigenvalues)]
    best_quat = best_quat / np.linalg.norm(best_quat)  # 归一化齐次处理
    
    qw, qx, qy, qz = best_quat[0], best_quat[1], best_quat[2], best_quat[3]
    
    # 8. 计算拟合误差（与原程序定义完全一致：所有点到投影直线的平均欧氏距离）
    distances = []
    for point, proj in zip(positions, projections):
        dist = np.linalg.norm(point - proj)
        distances.append(dist)
    fit_error = np.mean(distances)
    
    # 9. 返回拟合结果（接口定义、键值对命名与原程序 100% 保持一致）
    return {
        'fitted_center': [mean_point[0], mean_point[1], mean_point[2], qw, qx, qy, qz],
        'fit_error': fit_error,                                    # 拟合误差（米）
        'centers': center_poses,                                   # 输入的原始数据
        'projections': [p.tolist() for p in projections],          # 投影线上的点列表
        'direction_vector': direction_vector.tolist()              # 拟合出的主方向
    }


def transform_pose(pose, T):
    """
    通用位姿坐标转换：将位姿从源坐标系转换到目标坐标系（左乘变换矩阵）

    参数：
        pose: 源坐标系中的位姿（list格式）[x, y, z, qw, qx, qy, qz]
            前3个元素：位置坐标（单位：米(m)）
            后4个元素：四元数（无量纲，已归一化）
        T: 源坐标系到目标坐标系的 4x4 齐次变换矩阵（numpy数组）

    返回：
        list: 目标坐标系中的位姿 [x, y, z, qw, qx, qy, qz]，所有元素均为float类型
            前3个元素：位置坐标（单位：米(m)）
            后4个元素：四元数（无量纲，已归一化）

    转换公式：
        位置：P_target = T * P_source（齐次坐标变换）
        姿态：R_target = R_T * R_source（旋转矩阵相乘）

    算法步骤：
        1. 提取源坐标系中的位置，转换为齐次坐标
        2. 使用变换矩阵计算目标坐标系中的位置
        3. 提取源坐标系中的四元数，转换为旋转矩阵
        4. 提取变换矩阵中的旋转部分
        5. 旋转矩阵相乘，得到目标坐标系中的旋转
        6. 将旋转矩阵转换回四元数
        7. 合并位置和四元数，返回目标坐标系中的位姿
    """
    # 1. 提取源坐标系中的位置（米）
    A_pos_m = np.array(pose[0:3])

    # 2. 转换为齐次坐标（添加齐次分量1）
    A_pos_homo = np.append(A_pos_m, 1.0)

    # 3. 使用变换矩阵计算目标坐标系中的位置
    B_pos_m = np.dot(T, A_pos_homo)[0:3]

    # 4. 提取源坐标系中的四元数
    qw_a, qx_a, qy_a, qz_a = pose[3], pose[4], pose[5], pose[6]

    # 5. 将四元数转换为旋转矩阵对象
    R_A = R.from_quat([qx_a, qy_a, qz_a, qw_a])

    # 6. 提取变换矩阵中的旋转部分
    R_T = T[0:3, 0:3]
    R_T_obj = R.from_matrix(R_T)

    # 7. 计算目标坐标系中的旋转（旋转矩阵相乘）
    # R_target = R_T * R_source
    R_B = R_T_obj * R_A

    # 8. 将旋转矩阵转换回四元数
    B_quat_scipy = R_B.as_quat()
    qx_b, qy_b, qz_b, qw_b = B_quat_scipy[0], B_quat_scipy[1], B_quat_scipy[2], B_quat_scipy[3]

    # 9. 构建目标坐标系中的位姿
    B_pose = [
        B_pos_m[0], B_pos_m[1], B_pos_m[2],
        qw_b, qx_b, qy_b, qz_b
    ]

    return np.array(B_pose).tolist()


# def rotation_matrix_to_euler_deg(R_matrix):
#     """
#     将旋转矩阵转换为欧拉角（单位：度）
    
#     参数：
#         R_matrix: 3x3旋转矩阵
    
#     返回：
#         list: 欧拉角 [rx, ry, rz]（度），旋转顺序：XYZ
#     """
#     rot = R.from_matrix(R_matrix)
#     euler_deg = np.degrees(rot.as_euler('xyz'))
#     return euler_deg.tolist()


def calculate_relative_transform(flange_pose, target_pose=None):
    """
    计算当前法兰位姿与目标位姿之间的相对变换偏差
    
    参数：
        flange_pose: 当前法兰位姿 [x, y, z, qw, qx, qy, qz]
        target_pose: 目标位姿 [x, y, z, qw, qx, qy, qz]，默认为None（从Config读取）
                     若传入具体值，则使用传入值覆盖配置
       
    返回：
        tuple: (delta_xyz_mm, delta_wxyz_deg)，均为list格式
            delta_xyz_mm: 相对位置偏差 [tx, ty, tz]，单位：毫米(mm)
            delta_wxyz_deg: 相对姿态偏差 [rx, ry, rz]，单位：度(deg)，旋转顺序：XYZ
    
    算法原理：
        偏差矩阵 delta_T = T_co @ inv(T_fo_desired)
        其中：T_co 为当前法兰到位姿的变换矩阵
              T_fo_desired 为目标法兰到位姿的变换矩阵
        从delta_T中解耦出平移向量（转换为mm）和旋转向量（转换为度）
    """
    from utils.config import Config
    
    if target_pose is None:
        target_pose = Config.TARGET_POSE
    
    T_co, _, _ = get_transform_matrix(flange_pose)
    T_fo_desired, _, _ = get_transform_matrix(target_pose)

    # 3. 核心偏差矩阵计算：delta_T = T_cf @ T_co @ inv(T_fo_desired)
    delta_T = T_co @ np.linalg.inv(T_fo_desired)

    # 4. 解耦偏差矩阵获取平移和旋转部分
    t = delta_T[0:3, 3]
    r_matrix = delta_T[0:3, 0:3]

    # 5. 使用 SciPy 将偏差旋转矩阵转为四元数，并重构为 [qw, qx, qy, qz] 格式
    rot_delta = R.from_matrix(r_matrix)
    qx, qy, qz, qw = rot_delta.as_quat() # SciPy 返回格式为 [qx, qy, qz, qw]
    delta_wxyz = [qw, qx, qy, qz]

    # 6. 使用 SciPy 的 as_rotvec 提取旋转向量 (等价于原 transforms3d 的 axis * angle)
    rot_vector = rot_delta.as_rotvec()  # 弧度制
    rx_deg, ry_deg, rz_deg = np.degrees(rot_vector) # 转换为度

    # 7. 位移转换为毫米
    delta_xyz_mm = t * 1000

    return delta_xyz_mm.tolist(), [float(rx_deg), float(ry_deg), float(rz_deg)]  
    

def HIKPose_to_homogenous_matrix(flange_pose,euler_style="XYZ"):
    """
    将海康机器人返回的法兰位姿 JSON/Dict 转换为 4x4 齐次变换矩阵
    海康机器人欧拉角：采用外旋XYZ格式(:X->Y->Z(XYZ_STATIC))
    参数:
        flange_pose (dict): 包含 x, y, z, rx, ry, rz 的字典
        
    返回:
        np.ndarray: 4x4 齐次变换矩阵 T (T_flange_to_base),旋转矩阵R，平移t
    """
    # 1. 提取平移向量 (x, y, z)
    x = flange_pose["x"]
    y = flange_pose["y"]   
    z = flange_pose["z"]
    
    t = np.array([x, y, z]) / 1000.0  # 毫米转米
    
    # 2. 提取旋转角 (rx, ry, rz)，海康标准通常为角度 (Degrees)
    rx = flange_pose["rx"]
    ry = flange_pose["ry"]
    rz = flange_pose["rz"]
    
    # 3. 构建旋转矩阵 (采用海康标准的 XYZ 欧拉角顺序: Extrinsic X-Y-Z )
    # 注意: scipy 中 'XYZ' 表示依次绕 fixed X, Y, Z 轴
    rot = R.from_euler(euler_style, [rx, ry, rz], degrees=True)
    R_matrix = rot.as_matrix() 
    
    # 4. 构建 4x4 齐次变换矩阵
    T = np.eye(4)
    T[:3, :3] = R_matrix
    T[:3, 3] = t
    logger.debug(f"转换后的变换矩阵 T: \n{T}")

    return T,R_matrix,t

def UR5Pose_to_homogenous_matrix(flange_pose):
    """
    将TCP位姿转换为4x4齐次变换矩阵
    参数：
        pose: [x, y, z, rx, ry, rz]，单位：mm, deg   
    返回：
        np.ndarray: 4x4 齐次变换矩阵 T (T_flange_to_base),旋转矩阵R，平移t
    """
    x, y, z = flange_pose[0] / 1000.0, flange_pose[1] / 1000.0, flange_pose[2] / 1000.0
    tt = np.array([x, y, z])

    rx, ry, rz = math.radians(flange_pose[3]), math.radians(flange_pose[4]), math.radians(flange_pose[5])
    
    angle = math.sqrt(rx**2 + ry**2 + rz**2)
    
    if angle < 1e-10:
        R = np.eye(3)
    else:
        axis = np.array([rx, ry, rz]) / angle
        
        c = math.cos(angle)
        s = math.sin(angle)
        t = 1 - c
        
        R = np.array([
            [t * axis[0]**2 + c, t * axis[0] * axis[1] - s * axis[2], t * axis[0] * axis[2] + s * axis[1]],
            [t * axis[0] * axis[1] + s * axis[2], t * axis[1]**2 + c, t * axis[1] * axis[2] - s * axis[0]],
            [t * axis[0] * axis[2] - s * axis[1], t * axis[1] * axis[2] + s * axis[0], t * axis[2]**2 + c]
        ])
    
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tt
    
    return T,R,tt


def quat_qwxyz_to_ur_rotvec(quat_qwxyz):
    """
    将 [qw, qx, qy, qz] 格式的四元数转换为 UR 机械臂的旋转矢量 [rx, ry, rz]
    输入：
        quat_qwxyz: list/array, [x, y, z, qw, qx, qy, qz]，单位：m

    返回：
        list: [x, y, z, rx, ry, rz]，单位：mm,deg
    """
    
    qw, qx, qy, qz = quat_qwxyz[3:]
    
    # 1. 调整顺序为 scipy 要求的 [qx, qy, qz, qw]
    quat_scipy = [qx, qy, qz, qw]
    
    # 2. 构建 Rotation 对象
    r = R.from_quat(quat_scipy)
    
    # 3. 转换为旋转矢量 (rotvec)，单位为弧度 rad
    rotvec = r.as_rotvec()

    # 4. 转换为度,并集合原7维数据的前3维位置(单位：mm)
    rotvec_deg = [quat_qwxyz[0] * 1000, quat_qwxyz[1] * 1000, quat_qwxyz[2] * 1000] + np.degrees(rotvec).tolist()
    
    return rotvec_deg

def quat_qwxyz_to_hik_XYZ(quat_qwxy):
    """
    将 四元数[x, y, z, qw, qx, qy, qz] 格式的四元数转换为海康机器人的位姿格式
    海康机器人欧拉角：采用外旋XYZ格式(:X->Y->Z(XYZ_STATIC))
    输入：
        quat_qwxyz: list/array, [x, y, z, qw, qx, qy, qz]，单位：m
        
    返回：
        list: [x, y, z, roll, pitch, yaw]，单位：m
        
    返回:
        list: [x, y, z, roll, pitch, yaw]，单位mm，deg
    """
    x, y, z, qw, qx, qy, qz = quat_qwxy
    # 1. 调整顺序为 scipy 要求的 [qx, qy, qz, qw]
    quat_scipy = [qx, qy, qz, qw]
    rot = R.from_quat(quat_scipy)
    roll, pitch, yaw = rot.as_euler('XYZ', degrees=True)
    # 转换为毫米
    x_mm = x * 1000
    y_mm = y * 1000
    z_mm = z * 1000

    return [x_mm, y_mm, z_mm, roll, pitch, yaw]



def offset_in_local_z_quat(pose_quat, z_offset_m):
    """
    在点自身的 Z 轴方向上进行平移偏移 (四元数输入)
    
    参数:
        pose_quat: list/array, [x, y, z, qw, qx, qy, qz], 平移单位为米
        z_offset_m: float, 沿自身 Z 轴平移的距离 (单位: 米, 正数表示沿着 Z 轴正向移动，负数表示反向)
        
    返回:
        new_pose_quat: list, 移动后在基坐标系下的位姿 [x, y, z, qw, qx, qy, qz]
    """
    x, y, z, qw, qx, qy, qz = pose_quat
    
    # 1. 构建初始点的齐次变换矩阵 T_P_B
    rot = R.from_quat([qx, qy, qz, qw])  # scipy 四元数顺序为 [qx, qy, qz, qw]
    R_matrix = rot.as_matrix()
    
    T_P_B = np.eye(4)
    T_P_B[:3, :3] = R_matrix
    T_P_B[:3, 3] = [x, y, z]
    
    # 2. 构建局部 Z 轴偏移矩阵 T_offset (T_P_P')
    T_offset = np.eye(4)
    T_offset[2, 3] = z_offset_m  # Z 轴平移量
    
    # 3. 右乘计算新位姿齐次矩阵 T_P'_B = T_P_B * T_offset
    T_new = T_P_B @ T_offset
    
    # 4. 从新齐次矩阵提取位置和四元数
    new_xyz = T_new[:3, 3].tolist()
    new_rot = R.from_matrix(T_new[:3, :3])
    new_qx, new_qy, new_qz, new_qw = new_rot.as_quat().tolist()
    
    new_pose_quat = new_xyz + [new_qw, new_qx, new_qy, new_qz]
    return new_pose_quat



