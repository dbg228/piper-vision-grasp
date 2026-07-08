# 接口说明

本文件汇总当前仓库中仿真和视觉模块的常用 ROS 接口，便于联调和协作开发。

## 仿真控制接口

来源：`src/piper_sim/README.md`

常用话题：

- `/joint_states`：多关节联合控制输入
- `/gazebo/joint1_position_controller/command`
- `/gazebo/joint2_position_controller/command`
- `/gazebo/joint3_position_controller/command`
- `/gazebo/joint4_position_controller/command`
- `/gazebo/joint5_position_controller/command`
- `/gazebo/joint6_position_controller/command`
- `/gazebo/joint7_position_controller/command`
- `/gazebo/joint8_position_controller/command`

说明：

- `joint_states_ctrl` 节点负责将 `/joint_states` 转换为各个关节控制器命令
- `joint7` 与夹爪联动时，需要结合具体控制脚本确认联动逻辑

## 实机控制接口

来源：根目录 `README.MD`

常用话题：

- `/arm_status`
- `/enable_flag`
- `/end_pose`
- `/end_pose_euler`
- `/joint_states`
- `/joint_states_single`
- `/pos_cmd`

常用服务：

- `/enable_srv`
- `/go_zero_srv`
- `/gripper_srv`
- `/reset_srv`
- `/stop_srv`

## 视觉接口

来源：`src/piper_vision/README.md`

常用话题：

- `/vision/detections`：检测结果数组
- `/vision/target_3d`：目标三维坐标
- `/vision/detection_image`：可视化检测图像

## 后续维护要求

- 新增 ROS 话题、服务、动作接口时，请同步更新本文件
- 如接口依赖特定参数文件、权重文件或外部硬件，请补充说明默认值和获取方式
