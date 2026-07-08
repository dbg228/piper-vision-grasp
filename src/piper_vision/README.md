# Piper Vision Package

基于YOLOv8和RealSense D435i的视觉处理ROS包，用于Piper机械臂的桌面分拣任务。

## 功能

- ✅ YOLOv8目标检测
- ✅ RealSense深度信息处理
- ✅ 3D坐标提取
- ✅ 视觉伺服控制（可选）

## 快速开始

### 1. 安装依赖

```bash
# 安装YOLOv8
pip3 install ultralytics

# 安装ROS依赖
sudo apt-get install ros-noetic-cv-bridge ros-noetic-image-transport
sudo apt-get install ros-noetic-tf2-ros
```

### 2. 编译

```bash
cd ~/piper_ros
catkin_make
source devel/setup.bash
```

### 3. 运行

```bash
# 启动完整系统（Gazebo仿真 + 视觉处理）
roslaunch piper_gazebo piper_sorting_demo.launch

# 或只启动视觉处理节点
roslaunch piper_vision yolo_vision.launch
```

### 4. 为当前桌面物体采图和训练

```bash
# 手动采图，按 s 保存，按 q 退出
roslaunch piper_vision collect_training_data.launch

# 自动采图示例
roslaunch piper_vision collect_training_data.launch auto_save:=true collect_rate:=1.5

# 检查当前数据集分布
rosrun piper_vision audit_yolo_dataset.py --dataset-yaml /home/duan/piper_ros2/src/piper_vision/config/tabletop_dataset.yaml

# 训练当前场景中的 cube/eraser/salt 自定义模型
roslaunch piper_vision train_yolo_tabletop.launch

# 当前 FOV/视角下 salt vs eraser 混淆修复：在现有 best.pt 上继续微调
roslaunch piper_vision train_yolo_tabletop_salt_focus.launch

# 使用训练后的模型推理
roslaunch piper_vision yolo_vision_tabletop.launch \
  model_path:=/home/duan/piper_ros2/runs/detect/piper_tabletop/weights/best.pt
```

数据集配置文件在 [config/tabletop_dataset.yaml](./config/tabletop_dataset.yaml)，
默认数据目录在 `/home/duan/piper_ros2/datasets/tabletop`。

### 当前视角补数据建议

- 先运行 `rosrun piper_vision audit_yolo_dataset.py --dataset-yaml /home/duan/piper_ros2/src/piper_vision/config/tabletop_dataset.yaml` 看 `salt` / `eraser` 的训练实例数。
- 针对当前相机 FOV，多补 20-40 张 `salt` 在画面下半部、接近抓取视角的图像。
- 同时补 15-30 张 `eraser` 的“硬负样本”，让它和 `salt` 出现在相近位置、相近尺度下。
- 这次混淆里，`salt` 很像被检测成了靠近 `(u≈635, v≈772)` 的 `eraser`，所以这一区域的样本最值得补。
- 补完后优先用 `train_yolo_tabletop_salt_focus.launch` 在现有 `best.pt` 上继续微调，而不是从零开始重训。

## 话题

- `/vision/detections` - YOLO检测结果
- `/vision/target_3d` - 3D目标位置
- `/vision/detection_image` - 带检测框的图像

## 配置

编辑 `config/yolo_config.yaml` 修改检测参数。

## 详细文档

参见 `YOLO_VISION_SETUP.md`
