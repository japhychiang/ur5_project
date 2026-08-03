#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
齐次变换矩阵工具模块
提供位姿与齐次矩阵之间的转换功能，以及矩阵级联运算

坐标单位：
- 位置：毫米(mm)
- 姿态：度(deg)
"""

import math
import numpy as np


def pose_to_homogeneous(pose):
    """
    将TCP位姿转换为4x4齐次变换矩阵
    
    参数：
        pose: [x, y, z, rx, ry, rz]，单位：mm, deg
    
    返回：
        np.ndarray: 4x4齐次变换矩阵
    """
    x, y, z = pose[0] / 1000.0, pose[1] / 1000.0, pose[2] / 1000.0
    rx, ry, rz = math.radians(pose[3]), math.radians(pose[4]), math.radians(pose[5])
    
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
    T[:3, 3] = [x, y, z]
    
    return T


def homogeneous_to_pose(T):
    """
    将4x4齐次变换矩阵转换为TCP位姿
    
    参数：
        T: 4x4齐次变换矩阵
    
    返回：
        list: [x, y, z, rx, ry, rz]，单位：mm, deg
    """
    x = T[0, 3] * 1000.0
    y = T[1, 3] * 1000.0
    z = T[2, 3] * 1000.0
    
    R = T[:3, :3]
    
    try:
        from scipy.spatial.transform import Rotation as R_scipy
        rot = R_scipy.from_matrix(R)
        rot_vec = rot.as_rotvec()
        rx, ry, rz = rot_vec[0], rot_vec[1], rot_vec[2]
    except ImportError:
        trace = np.trace(R)
        if trace > 3 - 1e-10:
            rx, ry, rz = 0.0, 0.0, 0.0
        elif trace < -1 + 1e-10:
            angle = math.pi
            if R[2, 2] > R[1, 1] and R[2, 2] > R[0, 0]:
                rx, ry, rz = 0.0, 0.0, angle
            elif R[1, 1] > R[0, 0]:
                rx, ry, rz = 0.0, angle, 0.0
            else:
                rx, ry, rz = angle, 0.0, 0.0
        else:
            angle = math.acos((trace - 1) / 2)
            s = 1 / (2 * math.sin(angle))
            rx = s * (R[2, 1] - R[1, 2]) * angle
            ry = s * (R[0, 2] - R[2, 0]) * angle
            rz = s * (R[1, 0] - R[0, 1]) * angle
    
    return [x, y, z, math.degrees(rx), math.degrees(ry), math.degrees(rz)]


def multiply_transforms(T1, T2):
    """
    矩阵级联运算：T_result = T1 · T2
    
    参数：
        T1: 第一个齐次变换矩阵
        T2: 第二个齐次变换矩阵
    
    返回：
        np.ndarray: 级联后的齐次变换矩阵
    """
    return T1 @ T2


def mmdeg_to_mrad(pose):
    """
    转换单位：mm, deg → m, rad
    
    参数：
        pose: [x, y, z, rx, ry, rz]，单位：mm, deg
    
    返回：
        list: [x, y, z, rx, ry, rz]，单位：m, rad
    """
    return [
        pose[0] / 1000.0,
        pose[1] / 1000.0,
        pose[2] / 1000.0,
        math.radians(pose[3]),
        math.radians(pose[4]),
        math.radians(pose[5])
    ]


def mrad_to_mmdeg(pose):
    """
    转换单位：m, rad → mm, deg
    
    参数：
        pose: [x, y, z, rx, ry, rz]，单位：m, rad
    
    返回：
        list: [x, y, z, rx, ry, rz]，单位：mm, deg
    """
    return [
        pose[0] * 1000.0,
        pose[1] * 1000.0,
        pose[2] * 1000.0,
        math.degrees(pose[3]),
        math.degrees(pose[4]),
        math.degrees(pose[5])
    ]