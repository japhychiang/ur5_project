#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from utils.config import Config
from utils.math_utils import get_transform_matrix

print("=" * 80)
print("测试 get_transform_matrix(Config.CAMERA_TO_FLANGE_POSE)")
print("=" * 80)

print(f"\n输入参数 CAMERA_TO_FLANGE_POSE:")
print(f"  {Config.CAMERA_TO_FLANGE_POSE}")

print(f"\n四元数解析（格式 [qw, qx, qy, qz]）:")
print(f"  qw = {Config.CAMERA_TO_FLANGE_POSE[3]}")
print(f"  qx = {Config.CAMERA_TO_FLANGE_POSE[4]}")
print(f"  qy = {Config.CAMERA_TO_FLANGE_POSE[5]}")
print(f"  qz = {Config.CAMERA_TO_FLANGE_POSE[6]}")

print(f"\n传递给 scipy 的四元数顺序（[qx, qy, qz, qw]）:")
print(f"  [{Config.CAMERA_TO_FLANGE_POSE[4]}, {Config.CAMERA_TO_FLANGE_POSE[5]}, {Config.CAMERA_TO_FLANGE_POSE[6]}, {Config.CAMERA_TO_FLANGE_POSE[3]}]")

T, R_matrix, t = get_transform_matrix(Config.CAMERA_TO_FLANGE_POSE)

print(f"\n=== 输出结果 ===")

print(f"\n1. 平移向量 t:")
print(f"  {t}")

print(f"\n2. 旋转矩阵 R_matrix:")
print(R_matrix)

print(f"\n3. 旋转矩阵行列式: {np.linalg.det(R_matrix):.12f}")
print(f"   是否为正交矩阵: {np.allclose(R_matrix @ R_matrix.T, np.eye(3), atol=1e-6)}")

print(f"\n4. 齐次变换矩阵 T (4x4):")
print(T)

print("\n" + "=" * 80)