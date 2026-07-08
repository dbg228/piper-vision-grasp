# 部署与运行说明

## 编译环境

```bash
cd /home/duan/piper_ros2
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## Gazebo 仿真

### 有夹爪仿真

```bash
roslaunch piper_gazebo piper_gazebo.launch
```

### 无夹爪仿真

```bash
roslaunch piper_gazebo piper_no_gripper_gazebo.launch
```

### 带 RealSense 的仿真

```bash
roslaunch piper_gazebo piper_gazebo_realsense.launch
```

### 带自定义场景的仿真

```bash
roslaunch piper_gazebo piper_gazebo_realsense_custom_world.launch
```

当前自定义场景文件：

- `src/piper_sim/piper_gazebo/worlds/main_scene.world`

## 视觉模块

### 启动基础检测

```bash
roslaunch piper_vision yolo_vision.launch
```

### 启动桌面场景检测

```bash
roslaunch piper_vision yolo_vision_tabletop.launch
```

### 训练桌面场景 YOLO 模型

```bash
roslaunch piper_vision train_yolo_tabletop.launch
```

## 运行建议

- 先完成 `catkin_make` 和 `source devel/setup.bash`
- 需要视觉功能时，先确认相机和模型路径配置正确
- 需要协作交接时，将常用启动命令、默认参数和模型获取方式同步补充到本文件
