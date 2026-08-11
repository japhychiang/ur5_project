#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import json
import os
import time
from utils.config import Config
from utils.logger import Logger
from comm.TCPClient import TCPClient
from utils.math_utils import (
    get_transform_matrix,
    least_squares_fit_pro,
    validate_vision_data,
    calculate_workpiece_orientation,
    calculate_point_center_pose,
    transform_pose,
    rotation_matrix_to_euler_deg,
    calculate_relative_transform
)

logger = Logger()


class VisionStatus:
    """
    视觉系统状态枚举
    与视觉系统返回的状态码一一对应
    """
    SUCCESS = 1           # 检测成功
    INVALID_COMMAND = 2   # 非法指令
    PROJECT_NOT_LOADED = 3  # 工程未加载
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
            # 默认命令（关节角度和TCP位姿已预配置）
            # 格式：p,1,0,j1,j2,j3,j4,j5,j6,x,y,z,rx,ry,rz\r
            # 单位：关节角度(deg)，位置(mm)，姿态(deg)
            command = "p,1,0,11.002,-88.692,79.962,-73.981,-94.013,142.773,-452.367,-194.417,479.289,-160.974,60.880,-5.519\r"
            
            # 如果传入了机器人控制器，动态构建命令
            if robot_ctrl:
                joints = robot_ctrl.get_joint_positions()
                tcp_pose = robot_ctrl.get_tcp_pose()
                if joints is None or tcp_pose is None:
                    logger.error('获取机器人状态失败，无法构建视觉命令')
                    return {'code': VisionStatus.OTHER_ERROR, 'message': '获取机器人状态失败'}
                command = f"p,1,0,{joints[0]},{joints[1]},{joints[2]},{joints[3]},{joints[4]},{joints[5]}"
                command += f",{tcp_pose[0]},{tcp_pose[1]},{tcp_pose[2]}"
                command += f",{tcp_pose[3]},{tcp_pose[4]},{tcp_pose[5]}\r"
            
            logger.info(f'command:{command}')

            # 发送命令到视觉系统
            response = self.tcp_client.send_command(command)
            logger.info(f'response:{response}')
            
            # 处理响应
            if response is None:
                return {'code': VisionStatus.OTHER_ERROR, 'message': '视觉系统无响应'}
            
            # 解析状态码
            status_code = int(response.strip())
            
            # 根据状态码返回对应的结果
            if status_code == VisionStatus.SUCCESS:
                return {'code': VisionStatus.SUCCESS, 'message': '视觉检测成功'}
            elif status_code == VisionStatus.INVALID_COMMAND:
                return {'code': VisionStatus.INVALID_COMMAND, 'message': '非法指令，请检查命令格式'}
            elif status_code == VisionStatus.PROJECT_NOT_LOADED:
                return {'code': VisionStatus.PROJECT_NOT_LOADED, 'message': '工程未加载，请先加载视觉工程'}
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
    
    def trigger_with_retry(self, max_retries=3):
        """
        带重试机制的视觉触发
        当单次触发失败时，自动重试多次
        
        参数：
            max_retries: 最大重试次数，默认3次
        
        返回：
            dict: {'code': 状态码, 'message': 消息}
        """
        for attempt in range(max_retries):
            result = self.trigger_with_robot()
            if result and result['code'] == VisionStatus.SUCCESS:
                return result
            
            # 记录失败日志，等待后重试
            logger.warning(f"视觉触发失败 (尝试 {attempt+1}/{max_retries}): {result.get('message', '')}")
            time.sleep(Config.VISION_RETRY_INTERVAL)
        
        # 所有重试都失败
        return {'code': VisionStatus.OTHER_ERROR, 'message': f'视觉触发失败，已重试{max_retries}次'}
    
    def trigger_and_load(self, max_retries=3, wait_interval=2, check_null=False, folder_path=None):
        """
        触发视觉工程并加载检测结果（带重试机制）
        
        参数：
            max_retries: 最大重试次数，默认3次
            wait_interval: 等待结果文件生成的时间（秒），默认2秒
            check_null: 是否检查数据中是否包含NULL，默认False
            folder_path: 视觉结果文件目录路径，默认从Config读取
        
        返回：
            tuple: (数据列表, 是否成功, 消息)
        """
        if folder_path is None:
            folder_path = Config.VISION_RESULT_FOLDER
        
        for attempt in range(max_retries):
            print(f"    [尝试 {attempt+1}/{max_retries}] 触发视觉工程")
            
            result = self.trigger_with_retry(max_retries=1)
            
            if result['code'] != VisionStatus.SUCCESS:
                print(f"      ✗ 视觉触发失败: {result['message']}")
                continue
            
            print(f"      ✓ 视觉触发成功，等待结果文件生成...")
            time.sleep(wait_interval)
            
            print(f"      加载视觉检测结果")
            vision_data, success, msg = self.load_vision_result(folder_path)
            

            if not success:
                print(f"      ✗ 视觉结果加载失败: {msg}")
                continue
            
            print(f"      ✓ 视觉结果加载成功，检测到 {len(vision_data)} 个特征点")
            
            if check_null:
                has_null = False
                for item in vision_data:
                    if item is None:
                        has_null = True
                        break
                    if isinstance(item, (list, tuple)):
                        if None in item:
                            has_null = True
                            break
                
                if has_null:
                    print(f"      ✗ 数据包含 NULL，重新采集")
                    continue
            
            return vision_data, True, "采集成功"
        
        return None, False, f'采集失败，已重试{max_retries}次'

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
                    # 将文件通过_分割，筛选出带数字部分的文件，可以严格筛选出xxx_数字.json文件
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

            #获取到文件路径名
            file_path = os.path.join(folder_path, latest_file)
   
            # 记录读取的文件路径和文件名，方便调试
            logger.info(f"读取视觉结果文件: {file_path}，文件名: {latest_file}")

            # 读取并解析JSON文件
            with open(file_path, 'r') as f:
                data = json.load(f)

            # 验证数据格式
            if not isinstance(data, list) or len(data) == 0:
                return None, False, "视觉结果数据为空"

            # 将已经读取的文件，名称改为converted_文件名
            os.rename(file_path, os.path.join(folder_path, f"converted_{latest_file}"))
            logger.info(f"已将文件重命名为: {os.path.join(folder_path, f'converted_{latest_file}')}")
            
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