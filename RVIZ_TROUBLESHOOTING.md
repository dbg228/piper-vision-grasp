# RViz显示问题排查指南

## 问题：RViz中什么也没有显示
# 终端 1：不要激活 conda
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_gazebo piper_gazebo_realsense.launch
bash

# 终端 2：也不要激活 conda，直接指定 IK 用 tv 环境
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
export PIPER_PINOCCHIO_PYTHON=/home/duan/.conda/envs/tv/bin/python
roslaunch piper piper_pinocchio_gazebo.launch
bash

# 终端 3：视觉检测也用系统 Python
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision yolo_vision.launch \
  model_path:=/home/duan/piper_ros2/runs/detect/piper_tabletop/weights/best.pt \
  confidence:=0.02 \
  imgsz:=960 \
  target_classes:=salt \
  enable_visual_servo:=false \
  max_depth:=2.0
bash

# 终端 4：发“移动到 salt 上方”的命令
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision move_to_detected_target.launch target_class:=salt



source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash

roslaunch piper_vision move_to_detected_target.launch \
  target_class:=salt \
  gazebo_model_name:=salt_1 \
  x_offset:=0.0 \
  y_offset:=0.0 \
  z_offset:=0.0 \
  hover_offset_z:=0.12 \
  min_safe_z:=0.18 \
  use_gazebo_truth:=true


### 快速检查

运行诊断脚本：
```bash
./scripts/check_rviz_setup.sh
```

### 常见原因及解决方法

#### 1. Fixed Frame设置错误

**症状**: RViz显示"No tf data"或"Fixed Frame [xxx] does not exist"

**解决方法**:
1. 在RViz的"Global Options"中，将"Fixed Frame"设置为：
   - `base_link` (推荐)
   - 或 `world`
   - 或 `arm_base` (如果使用旧版本URDF)

2. 检查TF树：
```bash
rosrun tf view_frames
evince frames.pdf
```

#### 2. robot_description参数未加载

**症状**: RobotModel显示为灰色或"Robot Model [Error]"

**检查方法**:
```bash
rosparam get /robot_description | head -n 10
```

**解决方法**:
- 确保Gazebo launch文件已正确加载URDF
- 检查launch文件中的参数设置：
```xml
<param name="robot_description" command="$(find xacro)/xacro --inorder '$(find piper_description)/urdf/piper_description_gazebo_realsense.xacro'" />
```

#### 3. robot_state_publisher未运行

**症状**: TF树不完整，只有部分坐标系

**检查方法**:
```bash
rosnode list | grep robot_state_publisher
```

**解决方法**:
确保launch文件中包含：
```xml
<node name="robot_state_publisher" pkg="robot_state_publisher" type="robot_state_publisher" 
      respawn="true" output="screen">
  <param name="publish_frequency" type="double" value="50.0" />
</node>
```

#### 4. 手动配置RViz

如果自动启动的RViz没有显示，可以手动配置：

**步骤1**: 启动RViz
```bash
rosrun rviz rviz
```

**步骤2**: 设置Fixed Frame
- 点击左侧"Global Options"
- 将"Fixed Frame"改为 `base_link` 或 `world`

**步骤3**: 添加RobotModel显示
- 点击左下角"Add"
- 选择"RobotModel"
- 在右侧属性中：
  - Robot Description: `robot_description`
  - Visual Enabled: ✓ (勾选)
  - Collision Enabled: 可选

**步骤4**: 添加TF显示
- 点击"Add"
- 选择"TF"
- 可以显示所有坐标系和连接关系

**步骤5**: 添加相机图像显示
- 点击"Add"
- 选择"Image"
- Image Topic: `/camera/color/image_raw`

**步骤6**: 添加点云显示（可选）
- 点击"Add"
- 选择"PointCloud2"
- Topic: `/camera/depth/points`
- Fixed Frame: `camera_optical_frame` 或 `base_link`

**步骤7**: 保存配置
- File → Save Config As
- 保存到 `src/piper_description/rviz/piper_realsense.rviz`

#### 5. 检查话题和TF

```bash
# 检查所有话题
rostopic list

# 检查TF发布
rostopic echo /tf -n 1

# 检查关节状态
rostopic echo /joint_states -n 1

# 检查相机图像
rostopic hz /camera/color/image_raw
```

#### 6. 常见错误信息

**错误**: "No tf data. Actual error: [Lookup would require extrapolation into the past]"
- **原因**: TF时间戳不匹配
- **解决**: 确保系统时间同步，重启roscore

**错误**: "Robot Model [Error]"
- **原因**: URDF文件有语法错误或路径不正确
- **解决**: 
```bash
# 检查URDF语法
rosrun xacro xacro --inorder src/piper_description/urdf/piper_description_gazebo_realsense.xacro > /tmp/test.urdf
check_urdf /tmp/test.urdf
```

**错误**: "Fixed Frame [xxx] does not exist"
- **原因**: Fixed Frame名称错误
- **解决**: 使用 `rosrun tf tf_monitor` 查看可用坐标系

### 推荐的RViz配置

使用已创建的配置文件：
```bash
rosrun rviz rviz -d $(rospack find piper_description)/rviz/piper_realsense.rviz
```

或通过launch文件自动启动（已更新）：
```bash
roslaunch piper_gazebo piper_gazebo_realsense.launch
```

### 验证清单

- [ ] Gazebo已启动并显示机械臂模型
- [ ] `robot_description`参数已加载
- [ ] `robot_state_publisher`节点正在运行
- [ ] TF正在发布（`rostopic echo /tf`有输出）
- [ ] RViz的Fixed Frame设置为`base_link`或`world`
- [ ] RobotModel显示已添加且Robot Description为`robot_description`
- [ ] 相机话题存在（`rostopic list | grep camera`）

### 如果仍然无法显示

1. **完全重启**:
```bash
# 关闭所有ROS节点
killall -9 gzserver gzclient rosmaster roscore
# 重新启动
roscore
# 在另一个终端
roslaunch piper_gazebo piper_gazebo_realsense.launch
```

2. **检查URDF文件路径**:
确保所有mesh文件路径正确，使用`rospack find`检查：
```bash
rospack find piper_description
```

3. **查看RViz日志**:
检查终端输出中的错误信息

4. **使用简化配置**:
先只添加Grid和TF，确认基础功能正常，再逐步添加其他显示项
直接抓取的测试代码
终端 1 启 Gazebo
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_gazebo piper_gazebo_realsense.launch
终端 2 启 IK
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
export PIPER_PINOCCHIO_PYTHON=/home/duan/.conda/envs/tv/bin/python
roslaunch piper piper_pinocchio_gazebo.launch
roslaunch piper piper_pinocchio_gazebo.launch
终端 3 启视觉
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision yolo_vision.launch \
  model_path:=/home/duan/piper_ros2/runs/detect/piper_tabletop/weights/best.pt \
  confidence:=0.02 \
  imgsz:=960 \
  target_classes:=salt \
  enable_visual_servo:=false \
  max_depth:=2.0
  终端 4 直接执行抓取
  conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision vision_grasp_executor.launch target_class:=salt



source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper piper_pinocchio_gazebo.launch \
  joint_command_topic:=/joint_states_cmd \
  cartesian_command_topic:=/pin_pos_cmd



source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision yolo_vision_tabletop.launch \
  model_path:=/home/duan/piper_ros2/runs/detect/piper_tabletop_salt_only_20260602/weights/best.pt \
  target_classes:=salt \
  enable_visual_servo:=false



source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision vision_grasp_executor.launch \
  target_class:=salt \
  transfer_enabled:=true \
  release_after_transfer:=true \
  transfer_target_model_name:=open_blue_box


现在的问题：
是，主要就是坐标问题，不是 vision_grasp_executor 这条流程自己乱了。
证据很直接：抓取节点只是把 /vision/target_3d 变换到 base_link，然后按这个点去发抓取位姿，vision_grasp_executor.py (line 127) 到 vision_grasp_executor.py (line 148) 是变换，vision_grasp_executor.py (line 258) 到 vision_grasp_executor.py (line 280) 是执行。你这次日志里的稳定目标是 (0.025, -0.106, 0.026)，这个点离机械臂底座太近了，不像桌面上那个盐盒的位置，所以它后面整套“上方-下降-闭合-抬起”虽然都执行了，但抓的是错地方。
还有一个次要问题是相机安装外参本身比较可疑，piper_description_gazebo_realsense.xacro (line 479) 这里现在是 xyz="-0.045 -0.009 0.08"、rpy="4.7124 0 0"。只要这组相机相对 gripper_base 的位姿和 Gazebo 实际光学坐标不完全一致，camera_depth_optical_frame -> base_link 变换出来的物体点就会偏很多。你前面用 Gazebo 真值时，盐盒相对底座大概在 x≈0.5, y≈0.1 一带，而现在视觉算出来只有 x≈0.025, y≈-0.106，这个差距已经不是夹爪姿态小误差了。
所以结论是：
这次没抓到，首因是目标 3D 点变到 base_link 后不对。
夹爪姿态不是完全垂直向下，这会影响成功率，但不是这次最主要的问题。
现在不建议靠 x_offset/y_offset 硬补，因为误差太大了。
下一步我建议做“正确修法”，不是继续盲抓：
先做一次“视觉坐标 vs Gazebo 真值”对比。
再据此改相机外参 xyz/rpy。
外参对了以后，再微调抓取姿态到更接近垂直向下。
你现在可以把“判定坐标”分成两个标准：

真值标准
salt 的目标真值就是：

相机系应接近 (-0.002, 0.113, 0.358)
底座系应接近 (0.500, 0.100, 0.017)
视觉标准
以后只要 /vision/target_3d 里 salt 出来了，就拿它直接比：

原始相机坐标是否接近 (-0.002, 0.113, 0.358)
TF 到 base_link 后是否接近 (0.500, 0.100, 0.017)
cd /home/duan/piper_ros2
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
固定俯视 RGB-D 相机
↓
标定 camera -> base_link
↓
YOLO 检测物体
↓
取 bbox 内深度点云
↓
按已知桌面高度 table_z 直接裁掉桌面点
↓
保留最大连通物体点云
↓
取顶面薄层点云
↓
PCA / 最小外接矩形求平面主方向
↓
生成少量候选抓取姿态
↓
MoveIt 做 IK + 碰撞检查
↓
按评分选最优姿态执行