#!/bin/bash

# RealSense D435i 安装验证脚本

echo "=========================================="
echo "RealSense D435i 安装验证脚本"
echo "=========================================="
echo ""

# 颜色定义
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 检查ROS环境
echo -e "${YELLOW}[1/6] 检查ROS环境...${NC}"
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}错误: ROS环境未设置。请运行: source /opt/ros/noetic/setup.bash${NC}"
    exit 1
fi
echo -e "${GREEN}✓ ROS_DISTRO = $ROS_DISTRO${NC}"
echo ""

# 检查工作空间
echo -e "${YELLOW}[2/6] 检查工作空间...${NC}"
if [ ! -f "devel/setup.bash" ]; then
    echo -e "${RED}错误: 工作空间未编译。请运行: catkin_make${NC}"
    exit 1
fi
source devel/setup.bash
echo -e "${GREEN}✓ 工作空间已编译${NC}"
echo ""

# 检查URDF文件
echo -e "${YELLOW}[3/6] 检查URDF文件...${NC}"
if [ ! -f "src/piper_description/urdf/realsense_d435i.xacro" ]; then
    echo -e "${RED}错误: realsense_d435i.xacro 文件不存在${NC}"
    exit 1
fi
if [ ! -f "src/piper_description/urdf/piper_description_gazebo_realsense.xacro" ]; then
    echo -e "${RED}错误: piper_description_gazebo_realsense.xacro 文件不存在${NC}"
    exit 1
fi
echo -e "${GREEN}✓ URDF文件存在${NC}"
echo ""

# 检查URDF语法
echo -e "${YELLOW}[4/6] 检查URDF语法...${NC}"
if ! rosrun xacro xacro --inorder src/piper_description/urdf/piper_description_gazebo_realsense.xacro > /dev/null 2>&1; then
    echo -e "${RED}错误: URDF语法错误。请检查xacro文件${NC}"
    exit 1
fi
echo -e "${GREEN}✓ URDF语法正确${NC}"
echo ""

# 检查launch文件
echo -e "${YELLOW}[5/6] 检查launch文件...${NC}"
if [ ! -f "src/piper_sim/piper_gazebo/launch/piper_with_gripper/piper_gazebo_realsense.launch" ]; then
    echo -e "${RED}错误: launch文件不存在${NC}"
    exit 1
fi
echo -e "${GREEN}✓ Launch文件存在${NC}"
echo ""

# 检查Gazebo
echo -e "${YELLOW}[6/6] 检查Gazebo...${NC}"
if ! command -v gazebo &> /dev/null; then
    echo -e "${RED}警告: Gazebo未安装${NC}"
else
    echo -e "${GREEN}✓ Gazebo已安装${NC}"
fi
echo ""

echo "=========================================="
echo -e "${GREEN}所有检查通过！${NC}"
echo "=========================================="
echo ""
echo "下一步操作:"
echo "1. 启动Gazebo仿真:"
echo "   roslaunch piper_gazebo piper_gazebo_realsense.launch"
echo ""
echo "2. 在另一个终端检查话题:"
echo "   rostopic list | grep camera"
echo ""
echo "3. 查看RGB图像:"
echo "   rosrun image_view image_view image:=/camera/color/image_raw"
echo ""
echo "4. 查看TF树:"
echo "   rosrun tf view_frames"
echo ""
