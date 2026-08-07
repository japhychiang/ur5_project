#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import json

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from services.VisionService import VisionService, VisionStatus


class TestVisionService:
    def __init__(self):
        self.vs = VisionService()
        self.results = []
    
    def test_vision_service_initialization(self):
        test_result = {
            'test_name': '视觉服务初始化测试',
            'success': True,
            'message': '',
            'details': []
        }
        
        try:
            vs = VisionService()
            test_result['details'].append({
                'item': '服务实例创建',
                'pass': True,
                'message': '视觉服务实例创建成功'
            })
        except Exception as e:
            test_result['success'] = False
            test_result['message'] = str(e)
            test_result['details'].append({
                'item': '服务实例创建',
                'pass': False,
                'message': f'创建失败: {e}'
            })
        
        self.results.append(test_result)
        return test_result
    
    def test_vision_status_enum(self):
        test_result = {
            'test_name': '视觉状态枚举测试',
            'success': True,
            'message': '',
            'details': []
        }
        
        expected_values = {
            'SUCCESS': 1,
            'INVALID_COMMAND': 2,
            'PROJECT_NOT_LOADED': 3,
            'NO_POINT_CLOUD': 4,
            'NO_RESULT': 5,
            'PLAN_FAILED': 6,
            'OTHER_ERROR': 7
        }
        
        for name, expected in expected_values.items():
            actual = getattr(VisionStatus, name, None)
            pass_check = actual == expected
            
            test_result['details'].append({
                'item': f'VisionStatus.{name}',
                'expected': expected,
                'actual': actual,
                'pass': pass_check
            })
            
            if not pass_check:
                test_result['success'] = False
        
        self.results.append(test_result)
        return test_result
    
    def test_tcp_client_creation(self):
        test_result = {
            'test_name': 'TCP客户端创建测试',
            'success': True,
            'message': '',
            'details': []
        }
        
        try:
            from comm.TCPClient import TCPClient
            tcp_client = TCPClient()
            
            test_result['details'].append({
                'item': 'TCP客户端实例创建',
                'pass': True,
                'message': 'TCP客户端创建成功'
            })
            
            test_result['details'].append({
                'item': '默认配置',
                'pass': True,
                'message': f'host={tcp_client.host}, port={tcp_client.port}'
            })
        except Exception as e:
            test_result['success'] = False
            test_result['message'] = str(e)
            test_result['details'].append({
                'item': 'TCP客户端实例创建',
                'pass': False,
                'message': f'创建失败: {e}'
            })
        
        self.results.append(test_result)
        return test_result
    
    def test_load_vision_result_file_not_found(self):
        test_result = {
            'test_name': '视觉结果加载测试（文件不存在）',
            'success': True,
            'message': '',
            'details': []
        }
        
        data, is_success, msg = self.vs.load_vision_result('/nonexistent/path')
        
        pass_check = not is_success
        
        test_result['details'].append({
            'item': '不存在路径处理',
            'expected_success': False,
            'actual_success': is_success,
            'message': msg,
            'pass': pass_check
        })
        
        test_result['success'] = pass_check
        self.results.append(test_result)
        return test_result
    
    def test_trigger_with_retry(self):
        test_result = {
            'test_name': '视觉触发重试测试',
            'success': True,
            'message': '',
            'details': []
        }
        
        try:
            result = self.vs.trigger_with_retry(max_retries=1)
            
            test_result['details'].append({
                'item': '触发重试调用',
                'pass': True,
                'message': f'返回码: {result.get("code")}, 消息: {result.get("message")}'
            })
            
            if result['code'] == VisionStatus.SUCCESS:
                test_result['details'].append({
                    'item': '触发成功',
                    'pass': True,
                    'message': '视觉系统响应正常'
                })
            else:
                test_result['details'].append({
                    'item': '触发结果（预期可能失败，因为无硬件）',
                    'pass': True,
                    'message': f'状态码: {result["code"]}, 消息: {result["message"]}'
                })
        except Exception as e:
            test_result['success'] = False
            test_result['message'] = str(e)
            test_result['details'].append({
                'item': '触发重试调用',
                'pass': False,
                'message': f'调用失败: {e}'
            })
        
        self.results.append(test_result)
        return test_result
    
    def run_all_tests(self):
        print("=" * 70)
        print("视觉服务测试")
        print("=" * 70)
        
        self.test_vision_service_initialization()
        self.test_vision_status_enum()
        self.test_tcp_client_creation()
        self.test_load_vision_result_file_not_found()
        self.test_trigger_with_retry()
        
        return self.results


if __name__ == "__main__":
    tester = TestVisionService()
    # results = tester.run_all_tests()
    
    # for result in results:
    #     print(f"\n{result['test_name']}: {'✓ 通过' if result['success'] else '✗ 未通过'}")
    #     if 'details' in result:
    #         for detail in result['details']:
    #             status = '✓' if detail.get('pass', True) else '✗'
    #             print(f"  {status} {detail.get('item', '')}")


    tester.test_trigger_with_retry()