#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
数据收集脚本
从RealSense相机收集图像用于训练
"""

import rospy
import cv2
import os
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from datetime import datetime

class DataCollector:
    def __init__(self):
        rospy.init_node('data_collector', anonymous=True)
        
        # 参数
        self.save_dir = rospy.get_param('~save_dir', '~/dataset/images')
        self.image_topic = rospy.get_param('~image_topic', '/camera/color/image_raw')
        self.save_dir = os.path.expanduser(self.save_dir)
        self.collect_rate = rospy.get_param('~collect_rate', 1.0)  # 每秒收集几张
        self.auto_save = rospy.get_param('~auto_save', False)
        self.show_window = rospy.get_param('~show_window', not self.auto_save)
        
        # 创建保存目录
        os.makedirs(self.save_dir, exist_ok=True)
        
        self.bridge = CvBridge()
        self.image_count = 0
        self.last_save_time = rospy.Time.now()
        self.current_image = None
        self.current_image_msg = None
        
        # 订阅RGB图像
        rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1)
        
        rospy.loginfo("Data Collector started")
        rospy.loginfo("Subscribing image topic: %s", self.image_topic)
        rospy.loginfo("Saving images to: %s", self.save_dir)
        rospy.loginfo("Press 's' to save image, 'q' to quit")
        rospy.loginfo("Or images will be saved automatically at %.1f Hz", self.collect_rate)

        self.rate = rospy.Rate(self.collect_rate)
        rospy.on_shutdown(self.on_shutdown)

        if self.auto_save:
            rospy.loginfo("Auto-save mode enabled")
            self.auto_save_loop()
        else:
            rospy.loginfo("Manual save mode - use 's' key to save")
            self.manual_save_loop()
    
    def image_callback(self, msg):
        """图像回调函数"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.current_image = cv_image
            self.current_image_msg = msg

        except Exception as e:
            rospy.logerr("Image processing error: %s", e)
    
    def save_image(self, cv_image):
        """保存图像"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        filename = f"img_{timestamp}_{self.image_count:05d}.jpg"
        filepath = os.path.join(self.save_dir, filename)
        
        cv2.imwrite(filepath, cv_image)
        self.image_count += 1
        self.last_save_time = rospy.Time.now()
        
        rospy.loginfo("Saved image %d: %s", self.image_count, filename)

    def auto_save_loop(self):
        """自动保存循环"""
        while not rospy.is_shutdown():
            if self.current_image is not None:
                now = rospy.Time.now()
                if (now - self.last_save_time).to_sec() >= (1.0 / max(self.collect_rate, 1e-3)):
                    self.save_image(self.current_image)
            self.rate.sleep()

    def manual_save_loop(self):
        """手动保存循环"""
        while not rospy.is_shutdown():
            if self.current_image is not None:
                if self.show_window:
                    cv2.imshow('Data Collector - Press s to save, q to quit', self.current_image)
                key = cv2.waitKey(1) & 0xFF

                if key == ord('s'):
                    self.save_image(self.current_image)
                elif key == ord('q'):
                    break
            
            self.rate.sleep()

        cv2.destroyAllWindows()
        rospy.loginfo("Collected %d images", self.image_count)

    def on_shutdown(self):
        cv2.destroyAllWindows()

if __name__ == '__main__':
    try:
        DataCollector()
    except rospy.ROSInterruptException:
        cv2.destroyAllWindows()
        pass
