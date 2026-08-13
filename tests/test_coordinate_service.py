#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import json
import numpy as np
import logging

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from services.CoordinateService import CoordinateService
from utils.math_utils import validate_vision_data


class TestCoordinateService:
    def __init__(self):
        self.cs = CoordinateService()
        self.results = []
    
    def load_test_data(self, file_name):
        file_path = os.path.join(os.path.dirname(__file__), 'data', file_name)
        with open(file_path, 'r') as f:
            return json.load(f)
    
    def test_phase_one_alignment(self):
        test_data = self.load_test_data('phase_one_test_data.json')
        
        print(f"\n=== 阶段一：姿态对齐测试 ===")
        print(f"原始数据（相机坐标系）:")
        for i, point in enumerate(test_data['input']):
            print(f"  点{i+1}: x={point[0]:.6f}, y={point[1]:.6f}, z={point[2]:.6f}")
       
        #手动补充法兰位姿
        flange_pose = {
            "x":555.6749,
            "y":-1033.9090,
            "z":936.3952,
            "rx":-179.5168,
            "ry":-2.2922,
            "rz":-2.6337
        }

        result, is_success, msg = self.cs.phase_one_alignment(test_data['input'], flange_pose)
        
        print(f"\n计算结果:")
        print(f"  is_success: {is_success}")
        print(f"  message: {msg}")

        if is_success:
            print(f"  center_pose（相机坐标系）: {result['center_pose']}")
            print(f"  flange_pose（法兰坐标系）: {result['flange_pose']}")
            print(f"  delta_pose（法兰坐标系）: {result['delta_pose']}")
            print(f" base_pose(基坐标系)：{result['base_pose']}")

        test_result = {
            'test_name': '阶段一：姿态对齐测试',
            'success': is_success,
            'message': msg,
            'details': []
        }
        
        if is_success:
            center_pose = result['center_pose']
            expected_center = test_data['expected_center']
            delta_pose = result['delta_pose']
            expected_delta = test_data['expected_orientation_deg']
            tolerance_mm = test_data['tolerance_mm']
            tolerance_deg = test_data['tolerance_deg']
            
            pos_diff = np.abs(np.array(center_pose[:3]) - np.array(expected_center[:3])) * 1000
            orient_diff = np.abs(np.array(delta_pose) - np.array(expected_delta))
            
            pos_check = np.all(pos_diff < tolerance_mm)
            orient_check = np.all(orient_diff < tolerance_deg)
            
            test_result['details'].append({
                'item': '4孔中心位置（相机坐标系）',
                'actual': center_pose[:3],
                'expected': expected_center[:3],
                'diff_mm': pos_diff.tolist(),
                'tolerance_mm': tolerance_mm,
                'pass': pos_check
            })
            
            test_result['details'].append({
                'item': '工件姿态（法兰坐标系偏差）',
                'actual': delta_pose,
                'expected': expected_delta,
                'diff_deg': orient_diff.tolist(),
                'tolerance_deg': tolerance_deg,
                'pass': orient_check
            })
            
            test_result['success'] = pos_check and orient_check
        
        self.results.append(test_result)
        return test_result
    
    def test_phase_two_fitting(self):
        
    #    test_data = self.load_test_data('phase_two_test_data.json')
    #    vision_data_list = [test_data['input']] * 4
        vision_data_list =[
            [
    [
        -0.15587866307421572,
        -0.012837332199730649,
        0.3564256742009299,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ],
    [
        -0.15283376140955468,
        0.060156963535769555,
        0.3572023727188058,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ],
    [
        -0.08291024976724394,
        -0.014858828412263148,
        0.35429278215505117,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ],
    [
        -0.07986779335526177,
        0.05813663225326401,
        0.3549904747691046,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ]
],
            [
    [
        -0.15587866307421572,
        -0.012837332199730649,
        0.3564256742009299,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ],
    [
        -0.15283376140955468,
        0.060156963535769555,
        0.3572023727188058,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ],
    [
        -0.08291024976724394,
        -0.014858828412263148,
        0.35429278215505117,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ],
    [
        -0.07986779335526177,
        0.05813663225326401,
        0.3549904747691046,
        -0.7068281441250382,
        0.005747596516597199,
        -0.016163789691939733,
        0.7071772562223846
    ]
]


        ]

        # 手动补充法兰位姿列表（2个采集点，每个对应一个法兰位姿）
        flange_pose_list = [
            {"x": 0, "y": 0, "z":0, "rx": 0, "ry":0, "rz": 0},
            {"x": 0, "y": 0, "z":0, "rx": 0, "ry":0, "rz": 0}
        ]
        
        result, is_success, msg = self.cs.phase_two_fitting(vision_data_list, flange_pose_list)

        test_result = {
            'test_name': '阶段二：中心拟合测试',
            'success': is_success,
            'message': msg,
            'details': []
        }

        if is_success:
            fitted_center = result['fitted_center']
            fit_error = result['fit_error']

            print(f"\n拟合中心(机器人基坐标系): {fitted_center}")
            print(f"拟合误差: {fit_error:.6f} mm")

            # 验证拟合中心格式（7元素：位置x,y,z + 四元数qw,qx,qy,qz）
            format_check = len(fitted_center) == 7

            # 验证拟合误差
            fit_error_check = fit_error < 0.01

            # 验证四元数归一化
            qw, qx, qy, qz = fitted_center[3], fitted_center[4], fitted_center[5], fitted_center[6]
            quat_norm = np.sqrt(qw**2 + qx**2 + qy**2 + qz**2)
            quat_norm_check = abs(quat_norm - 1.0) < 1e-6

            test_result['details'].append({
                'item': '拟合中心格式（7元素）',
                'actual': len(fitted_center),
                'expected': 7,
                'pass': format_check
            })

            test_result['details'].append({
                'item': '拟合误差',
                'actual': fit_error,
                'expected': '< 0.01 mm',
                'pass': fit_error_check
            })

            test_result['details'].append({
                'item': '四元数归一化',
                'actual': quat_norm,
                'expected': 1.0,
                'pass': quat_norm_check
            })

            test_result['success'] = format_check and fit_error_check and quat_norm_check

        self.results.append(test_result)
        return test_result
    
    def test_data_validation(self):
        test_data = self.load_test_data('validation_test_cases.json')
        
        test_result = {
            'test_name': '数据有效性验证测试',
            'success': True,
            'message': '',
            'details': []
        }
        
        all_pass = True
        
        for case in test_data['test_cases']:
            min_required = case.get('min_required', 4)
            valid_data, is_valid, msg = validate_vision_data(case['input'], min_required=min_required)
            
            actual_valid = is_valid
            expected_valid = case['expected_valid']
            
            pass_check = actual_valid == expected_valid
            
            detail = {
                'case_name': case['name'],
                'expected_valid': expected_valid,
                'actual_valid': actual_valid,
                'pass': pass_check
            }
            
            if 'expected_count' in case:
                detail['expected_count'] = case['expected_count']
                detail['actual_count'] = len(valid_data)
                count_check = len(valid_data) == case['expected_count']
                detail['count_pass'] = count_check
                pass_check = pass_check and count_check
            
            if 'expected_message' in case:
                detail['expected_message'] = case['expected_message']
                detail['actual_message'] = msg
                msg_check = case['expected_message'] in msg
                detail['message_pass'] = msg_check
                pass_check = pass_check and msg_check
            
            test_result['details'].append(detail)
            if not pass_check:
                all_pass = False
        
        test_result['success'] = all_pass
        self.results.append(test_result)
        return test_result
    
    def run_all_tests(self):
        print("=" * 70)
        print("坐标转换服务测试")
        print("=" * 70)
        
        self.test_phase_one_alignment()
        self.test_phase_two_fitting()
        self.test_data_validation()
        
        return self.results


if __name__ == "__main__":
    tester = TestCoordinateService()
    # results_one = tester.test_phase_one_alignment()   
    results_two = tester.test_phase_two_fitting()  
    # results = tester.run_all_tests()
   
    # if results:
    #     print(f"\n测试结果: {'✓ 通过' if results['success'] else '✗ 未通过'}")
    #     print(f"消息: {results['message']}")
    #     if 'details' in results:
    #         for detail in results['details']:
    #             status = '✓' if detail.get('pass', True) else '✗'
    #             item_name = detail.get('item', detail.get('case_name', ''))
    #             print(f"  {status} {item_name}")
    # #             status = '✓' if detail.get('pass', True) else '✗'
    # #             print(f"  {status} {detail.get('item', detail.get('case_name', ''))}")