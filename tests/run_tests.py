#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import json
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tests.test_coordinate_service import TestCoordinateService
from tests.test_vision_service import TestVisionService


def generate_report(results, output_path):
    report = {
        'report_title': '坐标转换服务与视觉服务测试报告',
        'report_date': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        'test_summary': {},
        'test_details': []
    }
    
    total_tests = 0
    passed_tests = 0
    failed_tests = 0
    
    for category, category_results in results.items():
        category_summary = {
            'category': category,
            'total': len(category_results),
            'passed': 0,
            'failed': 0,
            'tests': []
        }
        
        for test_result in category_results:
            total_tests += 1
            if test_result['success']:
                passed_tests += 1
                category_summary['passed'] += 1
            else:
                failed_tests += 1
                category_summary['failed'] += 1
            
            category_summary['tests'].append({
                'name': test_result['test_name'],
                'success': test_result['success'],
                'message': test_result.get('message', ''),
                'details': test_result.get('details', [])
            })
        
        report['test_summary'][category] = category_summary
        report['test_details'].extend(category_results)
    
    report['test_summary']['overall'] = {
        'total': total_tests,
        'passed': passed_tests,
        'failed': failed_tests,
        'pass_rate': passed_tests / total_tests * 100 if total_tests > 0 else 0
    }
    
    with open(output_path, 'w', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    
    return report


def print_report(report):
    print("\n" + "=" * 70)
    print(report['report_title'])
    print("=" * 70)
    print(f"报告日期: {report['report_date']}")
    print("\n" + "-" * 70)
    print("测试概览")
    print("-" * 70)
    
    overall = report['test_summary']['overall']
    print(f"总测试数: {overall['total']}")
    print(f"通过数: {overall['passed']}")
    print(f"失败数: {overall['failed']}")
    print(f"通过率: {overall['pass_rate']:.2f}%")
    
    for category, summary in report['test_summary'].items():
        if category == 'overall':
            continue
        print(f"\n[{category}]")
        print(f"  总数: {summary['total']}, 通过: {summary['passed']}, 失败: {summary['failed']}")
    
    print("\n" + "-" * 70)
    print("测试详情")
    print("-" * 70)
    
    for result in report['test_details']:
        status = "✓" if result['success'] else "✗"
        print(f"\n{status} {result['test_name']}")
        if result.get('message'):
            print(f"  消息: {result['message']}")
        if result.get('details'):
            for detail in result['details']:
                detail_status = "✓" if detail.get('pass', True) else "✗"
                item_name = detail.get('item', detail.get('case_name', ''))
                print(f"    {detail_status} {item_name}")
                if 'diff_mm' in detail:
                    print(f"      偏差(mm): {detail['diff_mm']}")
                if 'diff_deg' in detail:
                    print(f"      偏差(deg): {detail['diff_deg']}")
                if 'message' in detail and not 'item' in detail:
                    print(f"      {detail['message']}")


def main():
    results = {}
    
    print("运行坐标转换服务测试...")
    coord_tester = TestCoordinateService()
    results['坐标转换服务'] = coord_tester.run_all_tests()
    
    print("\n运行视觉服务测试...")
    vision_tester = TestVisionService()
    results['视觉服务'] = vision_tester.run_all_tests()
    
    report_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 
                              '坐标转换服务与视觉服务测试报告.json')
    report = generate_report(results, report_path)
    
    print_report(report)
    
    print(f"\n测试报告已保存至: {report_path}")
    
    return report


if __name__ == "__main__":
    main()