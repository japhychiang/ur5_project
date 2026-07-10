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
    
    LOG_LEVEL = "INFO"
    LOG_FILE = "application.log"