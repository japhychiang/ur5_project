#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import json
import numpy as np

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

        result, is_success, msg = self.cs.phase_one_alignment(test_data['input'])
        
        print(f"\n计算结果:")
        print(f"  is_success: {is_success}")
        print(f"  message: {msg}")

        if is_success:
            print(f"  center_pose（相机坐标系）: {result['center_pose']}")
            print(f"  flange_pose（法兰坐标系）: {result['flange_pose']}")
            print(f"  delta_pose（法兰坐标系）: {result['delta_pose']}")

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
        test_data = self.load_test_data('phase_two_test_data.json')
        
        vision_data_list = [test_data['input']] * 4

        result, is_success, msg = self.cs.phase_two_fitting(vision_data_list)
        
        test_result = {
            'test_name': '阶段二：中心拟合测试',
            'success': is_success,
            'message': msg,
            'details': []
        }
        
        if is_success:
            center_pose = result['center_poses'][0]
            expected_center = test_data['expected_center']
            delta_xyz_mm = result['delta_xyz_mm']
            delta_rpy_deg = result['delta_rpy_deg']
            expected_offset_pos = test_data['expected_flange_offset_mm']
            expected_offset_rot = test_data['expected_flange_offset_deg']
            tolerance_mm = test_data['tolerance_mm']
            tolerance_deg = test_data['tolerance_deg']
            fit_error = result['fit_error']
            
            pos_diff = np.abs(np.array(center_pose[:3]) - np.array(expected_center[:3])) * 1000
            offset_pos_diff = np.abs(np.array(delta_xyz_mm) - np.array(expected_offset_pos))
            offset_rot_diff = np.abs(np.array(delta_rpy_deg) - np.array(expected_offset_rot))
            
            pos_check = np.all(pos_diff < tolerance_mm)
            offset_pos_check = np.all(offset_pos_diff < tolerance_mm)
            offset_rot_check = np.all(offset_rot_diff < tolerance_deg)
            fit_error_check = fit_error < 0.01
            
            test_result['details'].append({
                'item': '单点位中心位置',
                'actual': center_pose[:3],
                'expected': expected_center[:3],
                'diff_mm': pos_diff.tolist(),
                'tolerance_mm': tolerance_mm,
                'pass': pos_check
            })
            
            test_result['details'].append({
                'item': '法兰相对移动位置',
                'actual': delta_xyz_mm,
                'expected': expected_offset_pos,
                'diff_mm': offset_pos_diff.tolist(),
                'tolerance_mm': tolerance_mm,
                'pass': offset_pos_check
            })
            
            test_result['details'].append({
                'item': '法兰相对移动姿态',
                'actual': delta_rpy_deg,
                'expected': expected_offset_rot,
                'diff_deg': offset_rot_diff.tolist(),
                'tolerance_deg': tolerance_deg,
                'pass': offset_rot_check
            })
            
            test_result['details'].append({
                'item': '拟合误差',
                'actual': fit_error,
                'expected': '< 0.01',
                'pass': fit_error_check
            })
            
            test_result['success'] = pos_check and offset_pos_check and offset_rot_check and fit_error_check
        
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
    results_one = tester.test_phase_one_alignment()   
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