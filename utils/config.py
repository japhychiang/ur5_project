#!/usr/bin/env python3
# -*- coding: utf-8 -*-


class Config:
    ROBOT_IP = "192.168.1.100"
    ROBOT_RTDE_PORT = 30002
    
    VISION_IP = "127.0.0.1"
    VISION_PORT = 50000
    
    CAMERA_TO_FLANGE_POSE = [
        0.118718,
        0.040764,
        0.085525,
        0.707883,
        -0.010377,
        -0.009907,
        0.706184
    ]
    
    TARGET_POSE = [
        0.0,   # x (m) - 目标位置X坐标
        0.0,   # y (m) - 目标位置Y坐标
        0.0,   # z (m) - 目标位置Z坐标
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
    
    LOG_LEVEL = "INFO"
    LOG_FILE = "application.log"