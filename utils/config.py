#!/usr/bin/env python3
# -*- coding: utf-8 -*-


class Config:
    #UR5机器人IP地址
    ROBOT_IP = "192.168.2.50"
    ROBOT_RTDE_PORT = 30002

    #视觉系统IP地址，无需修改
    VISION_IP = "127.0.0.1"
    VISION_PORT = 50000

    #HIK视觉系统外参矩阵
    CAMERA_TO_FLANGE_POSE = [-0.092060435577906,0.19431235048899623,0.10130028926579371,-0.12354835749607167,0.0023190026671328825,0.0038844513715616457,0.9923282403641421]
    
    #UR5外参矩阵
    # CAMERA_TO_FLANGE_POSE = [
    #     0.11944020918306499,
    #     0.04080446148072123,
    #     0.0847865046697257,
    #     0.7102764800911775,
    #     -0.01017479172591611,
    #     -0.011212549433687683,
    #     0.7037599549404745
    # ]
  
  #用于计算相对位姿移动的时候的参数矩阵
    TARGET_POSE = [
        0.0,   # x (m) - 目标位置X坐标
        0.0,   # y (m) - 目标位置Y坐标
        0.15,   # z (m) - 目标位置Z坐标
        1.0,   # qw    - 目标姿态四元数实部（无旋转）
        0.0,   # qx    - 目标姿态四元数虚部X
        0.0,   # qy    - 目标姿态四元数虚部Y
        0.0    # qz    - 目标姿态四元数虚部Z
    ]

    #UR5软限制范围
    SOFT_LIMIT_X_MIN = -0.8
    SOFT_LIMIT_X_MAX = 0.8
    SOFT_LIMIT_X_MIN = -0.8
    SOFT_LIMIT_X_MAX = 0.8
    SOFT_LIMIT_Y_MIN = -0.8
    SOFT_LIMIT_Y_MAX = 0.8
    SOFT_LIMIT_Z_MIN = 0.1
    SOFT_LIMIT_Z_MAX = 1.2
    
    #UR5机器人最大重试次数
    MAX_CONNECT_RETRIES = 3
    RETRY_INTERVAL = 5

    #视觉系统最大重试次数
    MAX_VISION_RETRIES = 3
    VISION_RETRY_INTERVAL = 3
    
    #视觉系统结果文件夹
    VISION_RESULT_FOLDER = r"E:\center-refrac\1"

    # 阶段二拟合中心沿自身Z轴方向的偏移量（单位：米）
    # 用于补偿未设置工具坐标系时法兰与工件的距离，避免撞击
    # 负数表示沿自身Z轴负方向偏移（远离工件）
    PHASE_TWO_Z_OFFSET_M = -0.14

    LOG_LEVEL = "DEBUG"
    LOG_FILE = "application.log"