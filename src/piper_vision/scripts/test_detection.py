#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
测试脚本：查看检测结果和3D坐标
"""

import rospy
from piper_vision.msg import DetectionArray, Target3D

class DetectionTester:
    def __init__(self):
        rospy.init_node('detection_tester', anonymous=True)
        
        rospy.Subscriber('/vision/detections', DetectionArray, self.detection_callback)
        rospy.Subscriber('/vision/target_3d', Target3D, self.target3d_callback)
        
        rospy.loginfo("Detection Tester started. Waiting for detections...")
        rospy.spin()
        
    def detection_callback(self, msg):
        if len(msg.detections) > 0:
            print("\n=== Detection Results ===")
            for i, det in enumerate(msg.detections):
                print(f"Detection {i+1}:")
                print(f"  Class: {det.class_name}")
                print(f"  Confidence: {det.confidence:.2f}")
                print(f"  BBox: ({det.x1:.1f}, {det.y1:.1f}) to ({det.x2:.1f}, {det.y2:.1f})")
                print(f"  Center: ({det.center_x:.1f}, {det.center_y:.1f})")
    
    def target3d_callback(self, msg):
        print("\n=== 3D Target Position ===")
        print(f"Class: {msg.class_name}")
        print(f"Confidence: {msg.confidence:.2f}")
        print(f"Position ({msg.header.frame_id}):")
        print(f"  X: {msg.position.x:.3f} m")
        print(f"  Y: {msg.position.y:.3f} m")
        print(f"  Z: {msg.position.z:.3f} m")
        print(f"Size: major={msg.major_length:.3f} m, minor={msg.minor_length:.3f} m, height={msg.height:.3f} m")
        print(f"Grasp span: {msg.grasp_span:.3f} m")

if __name__ == '__main__':
    try:
        tester = DetectionTester()
    except rospy.ROSInterruptException:
        pass
