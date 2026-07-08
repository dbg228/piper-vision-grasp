#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
YOLOv8目标检测节点
订阅RGB图像，发布检测结果
"""

import rospy
import cv2
import numpy as np
import yaml
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge, CvBridgeError
from piper_vision.msg import Detection, DetectionArray
from std_msgs.msg import Header

class YOLODetector:
    @staticmethod
    def parse_bool(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ('true', '1', 'yes', 'on')
        return bool(value)

    @staticmethod
    def _parse_target_classes(raw_value):
        """Accept a YAML list or a comma-separated string for launch-file friendliness."""
        if isinstance(raw_value, list):
            return [str(item).strip() for item in raw_value if str(item).strip()]

        if isinstance(raw_value, str):
            stripped = raw_value.strip()
            if not stripped:
                return []

            if stripped.startswith('['):
                try:
                    parsed = yaml.safe_load(stripped)
                    if isinstance(parsed, list):
                        return [str(item).strip() for item in parsed if str(item).strip()]
                except yaml.YAMLError as exc:
                    rospy.logwarn("Failed to parse target_classes YAML list '%s': %s", raw_value, exc)

            return [item.strip() for item in stripped.split(',') if item.strip()]

        rospy.logwarn("Unsupported target_classes type %s, falling back to empty list", type(raw_value).__name__)
        return []

    def __init__(self):
        rospy.init_node('yolo_detector', anonymous=True)
        
        # 参数
        model_path = rospy.get_param('~model_path', 'yolov8n.pt')  # 默认使用nano版本
        self.confidence_threshold = rospy.get_param('~confidence', 0.5)
        self.inference_imgsz = int(rospy.get_param('~imgsz', 640))
        raw_target_classes = rospy.get_param('~target_classes', 'bottle,cup,box,toy')
        self.target_classes = self._parse_target_classes(raw_target_classes)
        self.image_topic = rospy.get_param('~image_topic', '/camera/depth/rgb_image_raw')
        self.camera_info_topic = rospy.get_param('~camera_info_topic', '/camera/depth/rgb_camera_info')
        self.max_detections_per_class = max(0, int(rospy.get_param('~max_detections_per_class', 0)))
        self.enable_bbox_smoothing = self.parse_bool(
            rospy.get_param('~enable_bbox_smoothing', True)
        )
        self.bbox_smoothing_alpha = float(rospy.get_param('~bbox_smoothing_alpha', 0.3))
        self.bbox_track_timeout = float(rospy.get_param('~bbox_track_timeout', 1.0))
        
        rospy.loginfo("Loading YOLO model: %s", model_path)
        try:
            from ultralytics import YOLO
            self.model = YOLO(model_path)
            rospy.loginfo("YOLO model loaded successfully")
        except ModuleNotFoundError as e:
            rospy.logerr("Missing dependency while loading YOLO: %s", getattr(e, 'name', 'unknown'))
            rospy.logerr("Install PyTorch and Ultralytics into the Python environment used by ROS, then retry.")
            rospy.signal_shutdown("Missing YOLO dependency")
            return
        except Exception as e:
            rospy.logerr("Failed to load YOLO model: %s", e)
            rospy.signal_shutdown("YOLO model loading failed")
            return
        
        self.bridge = CvBridge()
        
        # 订阅RGB图像和相机信息
        rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1)
        rospy.Subscriber(self.camera_info_topic, CameraInfo, self.camera_info_callback, queue_size=1)
        
        # 发布检测结果
        self.detection_pub = rospy.Publisher('/vision/detections', DetectionArray, queue_size=1)
        
        # 可选：发布带检测框的图像（用于可视化）
        self.image_pub = rospy.Publisher('/vision/detection_image', Image, queue_size=1)
        
        self.camera_info = None
        self.bbox_tracks = {}
        
        rospy.loginfo("YOLO Detector node started")
        rospy.loginfo("Target classes: %s", self.target_classes)
        rospy.loginfo("Confidence threshold: %.2f", self.confidence_threshold)
        rospy.loginfo("Inference image size: %d", self.inference_imgsz)
        rospy.loginfo("Max detections per class: %d", self.max_detections_per_class)
        rospy.loginfo("BBox smoothing: %s (alpha=%.2f)", self.enable_bbox_smoothing, self.bbox_smoothing_alpha)
        rospy.loginfo("Image topic: %s", self.image_topic)
        rospy.loginfo("Camera info topic: %s", self.camera_info_topic)
        
    def camera_info_callback(self, msg):
        """保存相机内参"""
        self.camera_info = msg

    def get_bbox_track(self, track_key):
        state = self.bbox_tracks.get(track_key)
        if state is None:
            return None

        if rospy.Time.now().to_sec() - state['stamp'] > self.bbox_track_timeout:
            self.bbox_tracks.pop(track_key, None)
            return None
        return state

    def smooth_candidate_bbox(self, track_key, candidate):
        if not self.enable_bbox_smoothing:
            return dict(candidate)

        alpha = float(np.clip(self.bbox_smoothing_alpha, 0.0, 1.0))
        cx = float(candidate['center_x'])
        cy = float(candidate['center_y'])
        width = float(candidate['x2'] - candidate['x1'])
        height = float(candidate['y2'] - candidate['y1'])

        state = self.get_bbox_track(track_key)
        if state is not None:
            cx = alpha * cx + (1.0 - alpha) * state['center_x']
            cy = alpha * cy + (1.0 - alpha) * state['center_y']
            width = alpha * width + (1.0 - alpha) * state['width']
            height = alpha * height + (1.0 - alpha) * state['height']

        smoothed = dict(candidate)
        smoothed['center_x'] = cx
        smoothed['center_y'] = cy
        smoothed['x1'] = cx - 0.5 * width
        smoothed['y1'] = cy - 0.5 * height
        smoothed['x2'] = cx + 0.5 * width
        smoothed['y2'] = cy + 0.5 * height

        self.bbox_tracks[track_key] = {
            'stamp': rospy.Time.now().to_sec(),
            'center_x': cx,
            'center_y': cy,
            'width': width,
            'height': height,
        }
        return smoothed
        
    def image_callback(self, msg):
        """图像回调函数"""
        try:
            # 转换ROS图像到OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # YOLO检测
            results = self.model(
                cv_image,
                conf=self.confidence_threshold,
                imgsz=self.inference_imgsz,
                verbose=False,
            )
            
            # 创建检测结果消息
            detection_array = DetectionArray()
            detection_array.header = msg.header
            detection_array.header.frame_id = (
                self.camera_info.header.frame_id
                if self.camera_info is not None and self.camera_info.header.frame_id
                else msg.header.frame_id
            )
            candidates_by_class = {}
            
            # 处理检测结果
            for result in results:
                boxes = result.boxes
                if boxes is None or len(boxes) == 0:
                    continue
                    
                for box in boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    class_name = self.model.names[cls_id]
                    
                    # 只处理目标类别
                    if class_name in self.target_classes:
                        # 获取边界框坐标（像素坐标）
                        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                        center_x = (x1 + x2) / 2.0
                        center_y = (y1 + y2) / 2.0
                        
                        # 创建检测消息
                        candidates_by_class.setdefault(class_name, []).append({
                            'confidence': conf,
                            'x1': float(x1),
                            'y1': float(y1),
                            'x2': float(x2),
                            'y2': float(y2),
                            'center_x': float(center_x),
                            'center_y': float(center_y),
                        })

            for class_name, candidates in candidates_by_class.items():
                candidates.sort(key=lambda item: item['confidence'], reverse=True)
                if self.max_detections_per_class > 0:
                    candidates = candidates[:self.max_detections_per_class]

                for rank, candidate in enumerate(candidates):
                    candidate = self.smooth_candidate_bbox(
                        "{}:{}".format(class_name, rank),
                        candidate,
                    )
                    detection = Detection()
                    detection.class_name = class_name
                    detection.confidence = candidate['confidence']
                    detection.x1 = candidate['x1']
                    detection.y1 = candidate['y1']
                    detection.x2 = candidate['x2']
                    detection.y2 = candidate['y2']
                    detection.center_x = candidate['center_x']
                    detection.center_y = candidate['center_y']

                    detection_array.detections.append(detection)

                    # 在图像上绘制检测框（用于可视化）
                    cv2.rectangle(
                        cv_image,
                        (int(candidate['x1']), int(candidate['y1'])),
                        (int(candidate['x2']), int(candidate['y2'])),
                        (0, 255, 0),
                        2,
                    )
                    label = f"{class_name}: {candidate['confidence']:.2f}"
                    cv2.putText(
                        cv_image,
                        label,
                        (int(candidate['x1']), int(candidate['y1']) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        2,
                    )
            
            # 发布检测结果
            if len(detection_array.detections) > 0:
                self.detection_pub.publish(detection_array)
                rospy.loginfo("Published %d detections", len(detection_array.detections))
            
            # 发布带检测框的图像（用于调试）
            try:
                detection_image_msg = self.bridge.cv2_to_imgmsg(cv_image, "bgr8")
                detection_image_msg.header = msg.header
                self.image_pub.publish(detection_image_msg)
            except Exception as e:
                rospy.logwarn("Failed to publish detection image: %s", e)
                
        except CvBridgeError as e:
            rospy.logerr("CvBridge error: %s", e)
        except Exception as e:
            rospy.logerr("YOLO detection error: %s", e)

if __name__ == '__main__':
    try:
        detector = YOLODetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
