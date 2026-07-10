#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import os
import time
from utils.config import Config
from utils.logger import Logger
from comm.TCPClient import TCPClient


logger = Logger()


class VisionStatus:
    """
    视觉系统状态枚举
    与视觉系统返回的状态码一一对应
    """
    SUCCESS = 1           # 检测成功
    NO_POINT_CLOUD = 4    # 无点云数据
    NO_RESULT = 5         # 无检测结果
    PLAN_FAILED = 6       # 规划失败
    OTHER_ERROR = 7       # 其他错误


class VisionService:
    """
    视觉触发服务类
    负责与视觉系统的通信，包括触发图像采集、获取检测结果等操作
    """
    
    def __init__(self):
        # 创建TCP客户端实例，用于与视觉系统通信
        self.tcp_client = TCPClient()
        logger.info("视觉服务初始化完成")
    
    def trigger_with_robot(self, robot_ctrl=None):
        """
        带机器人状态的视觉触发
        将机器人关节角度和TCP位姿发送给视觉系统，用于坐标转换
        
        参数：
            robot_ctrl: 机器人控制器实例（可选），用于获取当前关节位置和TCP位姿
        
        返回：
            dict: {'code': 状态码, 'message': 消息}
        """
        try:
            # 默认关节角度和TCP位姿（全0）
            joints = [0.0] * 6
            tcp_pose = [0.0] * 6
            
            # 如果传入了机器人控制器，获取当前状态
            if robot_ctrl:
                joints = robot_ctrl.get_joint_positions()
                tcp_pose = robot_ctrl.get_tcp_pose()
            
            # 构建视觉触发命令字符串
            # 格式：p,1,0,j1,j2,j3,j4,j5,j6,tcp_x,tcp_y,tcp_z,tcp_r,tcp_p,tcp_yaw\r
            command = f"p,1,0,{joints[0]},{joints[1]},{joints[2]},{joints[3]},{joints[4]},{joints[5]}"
            command += f",{tcp_pose[0]},{tcp_pose[1]},{tcp_pose[2]}"
            command += f",{tcp_pose[3]},{tcp_pose[4]},{tcp_pose[5]}\r"
            
            # 发送命令到视觉系统
            response = self.tcp_client.send_command(command)
            
            # 处理响应
            if response is None:
                return {'code': VisionStatus.OTHER_ERROR, 'message': '视觉系统无响应'}
            
            # 解析状态码
            status_code = int(response.strip())
            
            # 根据状态码返回对应的结果
            if status_code == VisionStatus.SUCCESS:
                return {'code': VisionStatus.SUCCESS, 'message': '视觉检测成功'}
            elif status_code == VisionStatus.NO_POINT_CLOUD:
                return {'code': VisionStatus.NO_POINT_CLOUD, 'message': '无点云数据'}
            elif status_code == VisionStatus.NO_RESULT:
                return {'code': VisionStatus.NO_RESULT, 'message': '无检测结果'}
            elif status_code == VisionStatus.PLAN_FAILED:
                return {'code': VisionStatus.PLAN_FAILED, 'message': '规划失败'}
            else:
                return {'code': VisionStatus.OTHER_ERROR, 'message': f'未知错误: {status_code}'}
        
        except Exception as e:
            logger.error(f"视觉触发失败: {e}")
            return {'code': VisionStatus.OTHER_ERROR, 'message': str(e)}
    
    def trigger_with_retry(self, robot_ctrl=None, max_retries=3):
        """
        带重试机制的视觉触发
        当单次触发失败时，自动重试多次
        
        参数：
            robot_ctrl: 机器人控制器实例（可选）
            max_retries: 最大重试次数，默认3次
        
        返回：
            dict: {'code': 状态码, 'message': 消息}
        """
        for attempt in range(max_retries):
            result = self.trigger_with_robot(robot_ctrl)
            if result and result['code'] == VisionStatus.SUCCESS:
                return result
            
            # 记录失败日志，等待后重试
            logger.warning(f"视觉触发失败 (尝试 {attempt+1}/{max_retries}): {result.get('message', '')}")
            time.sleep(Config.VISION_RETRY_INTERVAL)
        
        # 所有重试都失败
        return {'code': VisionStatus.OTHER_ERROR, 'message': f'视觉触发失败，已重试{max_retries}次'}
    
    def load_vision_result(self, folder_path):
        """
        从指定目录加载视觉检测结果文件
        自动查找最新的JSON结果文件
        
        参数：
            folder_path: 视觉结果文件所在目录路径
        
        返回：
            tuple: (数据列表, 是否成功, 消息)
        """
        try:
            # 查找目录中所有有效的JSON文件
            json_files = []
            for f in os.listdir(folder_path):
                # 过滤条件：以.json结尾，不以converted开头（排除已转换文件）
                if f.endswith('.json') and not f.startswith('converted'):
                    parts = f.split('_')
                    # 文件名格式：前缀_数字.json，如 result_1.json
                    if len(parts) >= 2:
                        num_part = parts[1].split('.')[0]
                        if num_part.isdigit():
                            json_files.append(f)
            
            # 检查是否找到有效文件
            if not json_files:
                logger.error("未找到有效的JSON文件")
                return None, False, "未找到有效的JSON文件"
            
            # 选择序号最大的文件（最新的检测结果）
            latest_file = max(json_files, key=lambda x: int(x.split('_')[1].split('.')[0]))
            file_path = os.path.join(folder_path, latest_file)
            
            logger.info(f"读取视觉结果文件: {file_path}")
            
            # 读取并解析JSON文件
            with open(file_path, 'r') as f:
                data = json.load(f)
            
            # 验证数据格式
            if not isinstance(data, list) or len(data) == 0:
                return None, False, "视觉结果数据为空"
            
            return data, True, "读取成功"
        
        except FileNotFoundError:
            return None, False, "文件未找到"
        except json.JSONDecodeError:
            return None, False, "JSON格式错误"
        except Exception as e:
            logger.error(f"加载视觉结果失败: {e}")
            return None, False, str(e)
    
    def connect(self):
        """
        建立与视觉系统的TCP连接
        
        返回：
            bool: 连接是否成功
        """
        return self.tcp_client.connect()
    
    def disconnect(self):
        """断开与视觉系统的TCP连接"""
        self.tcp_client.disconnect()