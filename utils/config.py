#!/usr/bin/env python3
# -*- coding: utf-8 -*-


class Config:
    ROBOT_IP = "192.168.2.50"
    ROBOT_RTDE_PORT = 30002
    
    VISION_IP = "127.0.0.1"
    VISION_PORT = 50000

   # CAMERA_TO_FLANGE_POSE = [-0.092060435577906,0.19431235048899623,0.10130028926579371,-0.12354835749607167,0.0023190026671328825,0.0038844513715616457,0.9923282403641421]
    
    #UR5外参矩阵
    CAMERA_TO_FLANGE_POSE = [
        0.11944020918306499,
        0.04080446148072123,
        0.0847865046697257,
        0.7102764800911775,
        -0.01017479172591611,
        -0.011212549433687683,
        0.7037599549404745
    ]
  
    TARGET_POSE = [
        0.0,   # x (m) - 目标位置X坐标
        0.0,   # y (m) - 目标位置Y坐标
        0.15,   # z (m) - 目标位置Z坐标
        1.0,   # qw    - 目标姿态四元数实部（无旋转）
        0.0,   # qx    - 目标姿态四元数虚部X
        0.0,   # qy    - 目标姿态四元数虚部Y
        0.0    # qz    - 目标姿态四元数虚部Z
    ]
    
    SOFT_LIMIT_X_MIN = -0.8
    SOFT_LIMIT_X_MAX = 0.8
    SOFT_LIMIT_Y_MIN = -0.8
    SOFT_LIMIT_Y_MAX = 0.8
    SOFT_LIMIT_Z_MIN = 0.1
    SOFT_LIMIT_Z_MAX = 1.2
    
    MAX_CONNECT_RETRIES = 3
    RETRY_INTERVAL = 5
    
    MAX_VISION_RETRIES = 3
    VISION_RETRY_INTERVAL = 3
    
    VISION_RESULT_FOLDER = r"E:\center-refrac\1"

    # 机器人法兰位姿 JSON 文件路径（固定路径，由机械臂控制系统写入，供 CoordinateService 读取）
    # 文件内容为 dict 格式：{"x","y","z","rx","ry","rz"}，单位：mm 和 deg
    FLANGE_POSE_FILE = r"E:\center-refrac\flange_pose.json"

    LOG_LEVEL = "DEBUG"
    LOG_FILE = "application.log"