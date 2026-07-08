#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
YOLO训练脚本
用于训练自定义数据集
"""

import rospy
import os
import yaml


def load_yolo_class():
    """Lazy-load Ultralytics so we can print actionable dependency errors."""
    try:
        from ultralytics import YOLO
        return YOLO
    except ModuleNotFoundError as exc:
        missing = getattr(exc, 'name', 'unknown')
        rospy.logerr("Failed to import Ultralytics dependency: %s", missing)
        rospy.logerr("Current Python executable: %s", os.popen('which python3').read().strip())
        rospy.logerr("Install PyTorch/Ultralytics into this same Python environment, then retry.")
        raise

def train_yolo_model():
    """训练YOLO模型"""
    
    # 参数
    dataset_yaml = rospy.get_param('~dataset_yaml', '~/dataset/data.yaml')
    model_path = rospy.get_param('~model_path', '')
    model_size = rospy.get_param('~model_size', 'n')  # n, s, m, l, x
    epochs = rospy.get_param('~epochs', 100)
    batch_size = rospy.get_param('~batch_size', 16)
    img_size = rospy.get_param('~img_size', 640)
    device = rospy.get_param('~device', 'cpu')  # 'cpu' or 'cuda'
    project = rospy.get_param('~project', 'runs/detect')
    run_name = rospy.get_param('~run_name', 'piper_custom')
    patience = rospy.get_param('~patience', 100)
    workers = rospy.get_param('~workers', 8)
    cache = rospy.get_param('~cache', False)
    close_mosaic = rospy.get_param('~close_mosaic', 10)
    mosaic = rospy.get_param('~mosaic', 1.0)
    mixup = rospy.get_param('~mixup', 0.1)
    erasing = rospy.get_param('~erasing', 0.4)
    cls_gain = rospy.get_param('~cls_gain', 0.5)
    hsv_h = rospy.get_param('~hsv_h', 0.015)
    hsv_s = rospy.get_param('~hsv_s', 0.7)
    hsv_v = rospy.get_param('~hsv_v', 0.4)
    degrees = rospy.get_param('~degrees', 10.0)
    translate = rospy.get_param('~translate', 0.1)
    scale = rospy.get_param('~scale', 0.5)
    fliplr = rospy.get_param('~fliplr', 0.5)
    
    dataset_yaml = os.path.expanduser(dataset_yaml)
    model_path = os.path.expanduser(model_path) if model_path else ''
    
    rospy.loginfo("Starting YOLO training...")
    rospy.loginfo("Dataset: %s", dataset_yaml)
    if model_path:
        rospy.loginfo("Model path: %s", model_path)
    else:
        rospy.loginfo("Model size: yolov8%s", model_size)
    rospy.loginfo("Epochs: %d", epochs)
    rospy.loginfo("Project: %s", project)
    rospy.loginfo("Run name: %s", run_name)
    
    # 检查数据集文件
    if not os.path.exists(dataset_yaml):
        rospy.logerr("Dataset YAML file not found: %s", dataset_yaml)
        rospy.logerr("Please create data.yaml file with dataset configuration")
        return
    
    # 加载预训练模型
    model_name = model_path if model_path else f'yolov8{model_size}.pt'
    rospy.loginfo("Loading pretrained model: %s", model_name)
    YOLO = load_yolo_class()
    model = YOLO(model_name)
    
    # 训练
    try:
        results = model.train(
            data=dataset_yaml,
            epochs=epochs,
            imgsz=img_size,
            batch=batch_size,
            device=device,
            project=project,
            name=run_name,
            patience=patience,
            workers=workers,
            cache=cache,
            close_mosaic=close_mosaic,
            # 数据增强参数
            hsv_h=hsv_h,
            hsv_s=hsv_s,
            hsv_v=hsv_v,
            degrees=degrees,
            translate=translate,
            scale=scale,
            fliplr=fliplr,
            mosaic=mosaic,
            mixup=mixup,
            erasing=erasing,
            cls=cls_gain,
        )
        
        rospy.loginfo("Training completed!")
        rospy.loginfo("Best model saved at: %s/%s/weights/best.pt", project, run_name)
        rospy.loginfo("Last model saved at: %s/%s/weights/last.pt", project, run_name)
        
    except Exception as e:
        rospy.logerr("Training failed: %s", e)

if __name__ == '__main__':
    rospy.init_node('yolo_trainer', anonymous=True)
    try:
        train_yolo_model()
    except rospy.ROSInterruptException:
        pass
