# 项目文档导航

本仓库用于维护 Piper 机械臂在 ROS Noetic 环境下的控制、仿真与视觉相关代码。
为了满足团队协作和项目交接要求，请以本目录文档为入口，持续维护环境、开发、部署和接口说明。

## 文档列表

- [环境说明](ENVIRONMENT.md)
- [开发协作说明](DEVELOPMENT.md)
- [部署与运行说明](DEPLOYMENT.md)
- [接口说明](INTERFACE.md)

## 仓库结构概览

- `src/piper`：机械臂控制节点、脚本和基础控制逻辑
- `src/piper_description`：URDF、RViz、模型描述和显示相关文件
- `src/piper_moveit`：MoveIt 配置、规划和控制相关包
- `src/piper_sim`：Gazebo 与 MuJoCo 仿真相关功能
- `src/piper_vision`：YOLOv8、RealSense D435i 与 3D 目标定位相关功能
- `datasets/`：本地数据采集目录，仅用于训练和验证，默认不纳入版本控制
- `runs/`：训练输出目录，仅用于本地实验，默认不纳入版本控制

## 文档维护要求

- 文档应覆盖项目目的、目录结构、依赖环境、运行方式、接口输入输出和常见问题。
- 首页 `README.MD` 负责快速说明项目做什么、怎么开始。
- `docs/` 目录负责维护正式技术文档，内容应能让其他同事按步骤运行起来。
- 大文件、压缩包、原始数据集、训练结果和构建产物不要直接提交到仓库，可使用网盘分享并在文档中注明下载方式。

## 相关子模块文档

- [根目录 README](../README.MD)
- [仿真模块 README](../src/piper_sim/README.md)
- [视觉模块 README](../src/piper_vision/README.md)
