#!/bin/bash

# RViz设置检查脚本

echo "=========================================="
echo "RViz设置检查"
echo "=========================================="
echo ""

GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m'

# 检查ROS环境
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}错误: ROS环境未设置${NC}"
    exit 1
fi

echo -e "${YELLOW}[1] 检查robot_description参数...${NC}"
if rosparam get /robot_description > /dev/null 2>&1; then
    echo -e "${GREEN}✓ robot_description参数存在${NC}"
    rosparam get /robot_description | head -n 5
else
    echo -e "${RED}✗ robot_description参数不存在！${NC}"
    echo "  请确保Gazebo已启动并加载了URDF"
fi
echo ""

echo -e "${YELLOW}[2] 检查TF发布...${NC}"
if timeout 2 rostopic echo /tf -n 1 > /dev/null 2>&1; then
    echo -e "${GREEN}✓ TF正在发布${NC}"
    echo "  当前TF帧:"
    timeout 1 rosrun tf view_frames 2>/dev/null
    if [ -f frames.pdf ]; then
        echo -e "${GREEN}  TF树已保存到 frames.pdf${NC}"
    fi
else
    echo -e "${RED}✗ TF未发布！${NC}"
    echo "  检查robot_state_publisher是否运行"
fi
echo ""

echo -e "${YELLOW}[3] 检查相机话题...${NC}"
if rostopic list | grep -q "/camera"; then
    echo -e "${GREEN}✓ 相机话题存在:${NC}"
    rostopic list | grep camera
else
    echo -e "${RED}✗ 相机话题不存在${NC}"
fi
echo ""

echo -e "${YELLOW}[4] 检查关节状态...${NC}"
if rostopic list | grep -q "/joint_states"; then
    echo -e "${GREEN}✓ joint_states话题存在${NC}"
    if timeout 1 rostopic echo /joint_states -n 1 > /dev/null 2>&1; then
        echo -e "${GREEN}✓ joint_states正在发布数据${NC}"
    else
        echo -e "${YELLOW}⚠ joint_states存在但无数据${NC}"
    fi
else
    echo -e "${RED}✗ joint_states话题不存在${NC}"
fi
echo ""

echo -e "${YELLOW}[5] 推荐的RViz设置:${NC}"
echo "  Fixed Frame: base_link 或 world"
echo "  添加显示项:"
echo "    - RobotModel (Robot Description: robot_description)"
echo "    - TF (显示坐标系)"
echo "    - Image (话题: /camera/color/image_raw)"
echo "    - PointCloud2 (话题: /camera/depth/points)"
echo ""

echo "=========================================="
echo "如果RViz中看不到模型，请检查:"
echo "1. Fixed Frame是否正确 (base_link 或 world)"
echo "2. RobotModel的Robot Description是否为 'robot_description'"
echo "3. TF是否正常发布"
echo "=========================================="
