# 环境说明

## 推荐环境

- Ubuntu 20.04
- ROS Noetic
- Python 3
- Catkin 工作空间

## 基础依赖

控制和 MoveIt 相关依赖可参考仓库根目录 `README.MD`，常用安装命令如下：

```bash
pip3 install python-can
pip3 install piper_sdk

source /opt/ros/noetic/setup.bash
sudo apt-get install python3-wstool python3-catkin-tools python3-rosdep ros-noetic-ruckig
sudo apt-get install ros-noetic-eigen-stl-containers ros-noetic-geometric-shapes ros-noetic-pybind11-catkin
sudo apt-get install ros-noetic-moveit-resources-panda-moveit-config ros-noetic-ompl ros-noetic-warehouse-ros
sudo apt-get install ros-noetic-eigenpy ros-noetic-rosparam-shortcuts ros-noetic-moveit-msgs ros-noetic-srdfdom
```

视觉模块常用依赖如下：

```bash
pip3 install ultralytics
sudo apt-get install ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-tf2-ros
```

## 编译方式

```bash
cd /home/duan/piper_ros2
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## 可选硬件

- Piper 机械臂本体
- USB 转 CAN 模块
- Intel RealSense D435i 相机

## 环境目录约定

- `build/`、`devel/`、`log/`：本地构建产物，不提交到仓库
- `datasets/`：本地采集数据，不提交到仓库
- `runs/`：YOLO 训练结果和推理输出，不提交到仓库

## 说明

如果需要共享较大的模型文件、原始图片或训练结果，请通过公司网盘或共享盘分发，并在 `docs/` 或 `README.MD` 中记录下载方式和版本说明。
