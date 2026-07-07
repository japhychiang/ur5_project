#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import socket
import time
from utils.config import Config
from utils.logger import Logger


logger = Logger()


class TCPClient:
    def __init__(self, host=None, port=None):
        self.host = host or Config.VISION_IP
        self.port = port or Config.VISION_PORT
        self.socket = None
        self.connected = False
    
    def connect(self):
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.socket.connect((self.host, self.port))
            self.connected = True
            logger.info(f"TCP连接成功: {self.host}:{self.port}")
            return True
        except Exception as e:
            logger.error(f"TCP连接失败: {e}")
            self.connected = False
            return False
    
    def disconnect(self):
        if self.socket:
            try:
                self.socket.close()
                self.connected = False
                logger.info("TCP连接已断开")
            except Exception as e:
                logger.error(f"TCP断开失败: {e}")
    
    def send_command(self, command):
        if not self.connected:
            if not self.connect():
                return None
        
        try:
            self.socket.sendall(command.encode('utf-8'))
            logger.debug(f"已发送命令: {command}")
            
            self.socket.settimeout(5)
            response = self.socket.recv(1024)
            return response.decode('utf-8').strip()
        except socket.timeout:
            logger.error("TCP接收超时")
            return None
        except Exception as e:
            logger.error(f"TCP发送/接收失败: {e}")
            self.connected = False
            return None
    
    def send_command_with_retry(self, command, max_retries=3):
        for attempt in range(max_retries):
            result = self.send_command(command)
            if result:
                return result
            
            logger.warning(f"命令发送失败，重试 {attempt+1}/{max_retries}")
            time.sleep(1)
        
        return None