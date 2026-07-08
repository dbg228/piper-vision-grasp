#!/bin/bash

# 快速修复RViz显示问题的脚本

echo "=========================================="
echo "RViz快速修复脚本"
echo "=========================================="
echo ""

# 检查roscore是否运行
if ! rostopic list > /dev/null 2>&1; then
    echo "错误: roscore未运行，请先启动roscore"
    exit 1
fi

echo "[1] 检查robot_description..."
if rosparam get /robot_description > /dev/null 2>&1; then
    echo "✓ robot_description已加载"
else
    echo "✗ robot_description未加载，请确保Gazebo已启动"
    exit 1
fi

echo ""
echo "[2] 检查joint_states话题..."
JOINT_STATES_TOPIC=""
if rostopic list | grep -q "^/joint_states"; then
    JOINT_STATES_TOPIC="/joint_states"
    echo "✓ 找到 /joint_states"
elif rostopic list | grep -q "^/gazebo/joint_states"; then
    JOINT_STATES_TOPIC="/gazebo/joint_states"
    echo "✓ 找到 /gazebo/joint_states"
else
    echo "✗ 未找到joint_states话题"
    exit 1
fi

echo ""
echo "[3] 检查robot_state_publisher..."
if rosnode list | grep -q "robot_state_publisher"; then
    echo "✓ robot_state_publisher正在运行"
else
    echo "启动robot_state_publisher..."
    rosrun robot_state_publisher robot_state_publisher &
    sleep 2
fi

echo ""
echo "[4] 检查TF发布..."
sleep 1
if timeout 1 rostopic echo /tf -n 1 > /dev/null 2>&1; then
    echo "✓ TF正在发布"
else
    echo "✗ TF未发布，请检查robot_state_publisher"
fi

echo ""
echo "=========================================="
echo "现在请手动启动RViz并配置:"
echo ""
echo "1. 启动RViz:"
echo "   rosrun rviz rviz"
echo ""
echo "2. 设置Fixed Frame为: base_link 或 world"
echo ""
echo "3. 添加显示项:"
echo "   - Add → RobotModel"
echo "     Robot Description: robot_description"
echo "     Visual Enabled: ✓"
echo ""
echo "   - Add → TF"
echo ""
echo "   - Add → Image"
echo "     Image Topic: /camera/color/image_raw"
echo ""
echo "4. 如果仍然看不到，尝试:"
echo "   Fixed Frame: world"
echo "   或检查TF树: rosrun tf view_frames"
echo "=========================================="
