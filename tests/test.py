import numpy as np
from scipy.spatial.transform import Rotation as R

# 输入点位 [x, y, z, qw, qx, qy, qz]
pose = [
0.2305587796882028, -1.2605016540899232, 0.6857285638822734, -0.03417605847654118, -0.5254728708097436, 0.8500108808333297, 0.013847798919743288
]

xyz = pose[:3]
qw, qx, qy, qz = pose[3:]

# scipy 中四元数的输入顺序需为 [qx, qy, qz, qw]
quat_xyzw = [qx, qy, qz, qw]

# 转换为外旋 XYZ 欧拉角 (大写 'XYZ')
rot = R.from_quat(quat_xyzw)
roll, pitch, yaw = rot.as_euler('XYZ', degrees=True)

print("外旋 XYZ 欧拉角 (deg):")
print(f"roll  (rx): {roll:.6f}°")
print(f"pitch (ry): {pitch:.6f}°")
print(f"yaw   (rz): {yaw:.6f}°")

# 拼接为完整位姿数组
extrinsic_xyz_pose = xyz + [roll, pitch, yaw]
print("\n完整位姿 [x, y, z, roll, pitch, yaw]:")
print([round(v, 8) for v in extrinsic_xyz_pose])