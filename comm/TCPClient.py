#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import socket
import time
from utils.config import Config
from utils.logger import Logger


logger = Logger()


class TCPClient:
    """
    TCP通信客户端类
    负责与视觉系统建立TCP连接，发送命令并接收响应
    支持断线自动重连和命令重试机制
    """
    
    def __init__(self, host=None, port=None):
        """
        初始化TCP客户端
        
        参数：
            host: 视觉系统IP地址，默认从配置文件读取
            port: 视觉系统端口号，默认从配置文件读取
        """
        # 使用传入的参数或配置文件中的默认值
        self.host = host or Config.VISION_IP
        self.port = port or Config.VISION_PORT
        
        # 初始化socket对象和连接状态
        self.socket = None
        self.connected = False
    
    def connect(self):
        """
        建立与视觉系统的TCP连接
        
        返回：
            bool: 连接是否成功
        """
        try:
            # 创建TCP socket（IPv4，流式套接字）
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            
            # 设置socket选项：允许重用地址
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            
            # 连接到视觉系统
            self.socket.connect((self.host, self.port))
            
            # 更新连接状态
            self.connected = True
            logger.info(f"TCP连接成功: {self.host}:{self.port}")
            
            return True
        
        except Exception as e:
            # 连接失败，记录日志
            logger.error(f"TCP连接失败: {e}")
            self.connected = False
            return False
    
    def disconnect(self):
        """断开与视觉系统的TCP连接"""
        if self.socket:
            try:
                # 关闭socket连接
                self.socket.close()
                self.connected = False
                logger.info("TCP连接已断开")
            
            except Exception as e:
                logger.error(f"TCP断开失败: {e}")
    
    def send_command(self, command):
        """
        发送命令到视觉系统并接收响应
        
        参数：
            command: 命令字符串，格式由视觉系统协议定义
        
        返回：
            str: 视觉系统响应字符串，失败返回None
        """
        # 如果未连接，尝试自动重连
        if not self.connected:
            if not self.connect():
                return None
        
        try:
            # 发送命令（编码为UTF-8）
            self.socket.sendall(command.encode('utf-8'))
            logger.debug(f"已发送命令: {command}")
            
            # 设置接收超时（5秒）
            self.socket.settimeout(5)
            
            # 接收响应（最大1024字节）
            response = self.socket.recv(1024)
            
            # 返回解码后的响应字符串
            return response.decode('utf-8').strip()
        
        except socket.timeout:
            # 接收超时
            logger.error("TCP接收超时")
            return None
        
        except Exception as e:
            # 其他错误，标记连接断开
            logger.error(f"TCP发送/接收失败: {e}")
            self.connected = False
            return None
    
    def send_command_with_retry(self, command, max_retries=3):
        """
        带重试机制的命令发送
        当单次发送失败时，自动重试多次
        
        参数：
            command: 命令字符串
            max_retries: 最大重试次数，默认3次
        
        返回：
            str: 视觉系统响应字符串，所有重试失败返回None
        """
        for attempt in range(max_retries):
            # 尝试发送命令
            result = self.send_command(command)
            if result:
                return result
            
            # 记录失败日志，等待1秒后重试
            logger.warning(f"命令发送失败，重试 {attempt+1}/{max_retries}")
            time.sleep(1)
        
        # 所有重试都失败
        return None