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
    SUCCESS = 1
    NO_POINT_CLOUD = 4
    NO_RESULT = 5
    PLAN_FAILED = 6
    OTHER_ERROR = 7


class VisionService:
    def __init__(self):
        self.tcp_client = TCPClient()
        logger.info("视觉服务初始化完成")
    
    def trigger_with_robot(self, robot_ctrl=None):
        try:
            joints = [0.0] * 6
            tcp_pose = [0.0] * 6
            
            if robot_ctrl:
                joints = robot_ctrl.get_joint_positions()
                tcp_pose = robot_ctrl.get_tcp_pose()
            
            command = f"p,1,0,{joints[0]},{joints[1]},{joints[2]},{joints[3]},{joints[4]},{joints[5]}"
            command += f",{tcp_pose[0]},{tcp_pose[1]},{tcp_pose[2]}"
            command += f",{tcp_pose[3]},{tcp_pose[4]},{tcp_pose[5]}\r"
            
            response = self.tcp_client.send_command(command)
            
            if response is None:
                return {'code': VisionStatus.OTHER_ERROR, 'message': '视觉系统无响应'}
            
            status_code = int(response.strip())
            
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
        for attempt in range(max_retries):
            result = self.trigger_with_robot(robot_ctrl)
            if result and result['code'] == VisionStatus.SUCCESS:
                return result
            
            logger.warning(f"视觉触发失败 (尝试 {attempt+1}/{max_retries}): {result.get('message', '')}")
            time.sleep(Config.VISION_RETRY_INTERVAL)
        
        return {'code': VisionStatus.OTHER_ERROR, 'message': f'视觉触发失败，已重试{max_retries}次'}
    
    def load_vision_result(self, folder_path):
        try:
            json_files = []
            for f in os.listdir(folder_path):
                if f.endswith('.json') and not f.startswith('converted'):
                    parts = f.split('_')
                    if len(parts) >= 2:
                        num_part = parts[1].split('.')[0]
                        if num_part.isdigit():
                            json_files.append(f)
            
            if not json_files:
                logger.error("未找到有效的JSON文件")
                return None, False, "未找到有效的JSON文件"
            
            latest_file = max(json_files, key=lambda x: int(x.split('_')[1].split('.')[0]))
            file_path = os.path.join(folder_path, latest_file)
            
            logger.info(f"读取视觉结果文件: {file_path}")
            
            with open(file_path, 'r') as f:
                data = json.load(f)
            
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
        return self.tcp_client.connect()
    
    def disconnect(self):
        self.tcp_client.disconnect()