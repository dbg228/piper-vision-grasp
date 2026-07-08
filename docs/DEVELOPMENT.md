# 开发协作说明

## Gitea 仓库要求

- 公司项目仓库统一托管到 Gitea，仓库应设置为 `private`
- 项目组成员加入协作者列表后再开展协作
- 当前公司 Gitea 仅支持 HTTP 协议，不使用 SSH

Gitea 远程地址示例：

```bash
# 公司内网
http://192.168.1.31:19003/<group-or-user>/<repo>.git

# 公司外网
http://47.96.232.68:19003/<group-or-user>/<repo>.git
```

## 推荐分支策略

- `main`：稳定发布分支
- `dev`：团队集成分支
- `dev-xxx`：个人开发分支，例如 `dev-duan`

## 首次配置远程仓库

如果当前仓库还保留 GitHub 远程，推荐保留 GitHub 为参考源，并将 Gitea 设为主要远程：

```bash
cd /home/duan/piper_ros2
git remote rename origin github
git remote add origin http://192.168.1.31:19003/<group-or-user>/<repo>.git
git remote -v
```

## 日常开发流程

1. 同步远程最新代码

```bash
git fetch origin
git checkout dev
git pull origin dev
```

2. 切回个人分支并同步 `dev`

```bash
git checkout dev-duan
git rebase dev
```

3. 开发完成后查看改动

```bash
git status
git diff
```

4. 仅提交本次需要的文件

```bash
git add <file-or-dir>
git commit -m "clear summary of this change"
```

5. Push 前再次同步 `dev`

```bash
git fetch origin
git rebase origin/dev
git push origin dev-duan
```

## 提交前检查清单

- 文件名是否见名知义
- `git status` 中是否混入无关文件
- 是否误提交 `build/`、`devel/`、`datasets/`、`runs/` 等大文件目录
- README 和 `docs/` 是否同步更新
- 是否查看 issue、评论和协作反馈

## 推荐工具

- VS Code 插件：`Git Graph`
- VS Code 插件：`Todo Tree`

代码中建议使用如下标签辅助协作：

- `TODO`：后续待完成事项
- `NOTE`：重要说明
- `BUG`：已确认问题
- `FIXME`：必须修复的问题
- `TEST`：待补充测试或验证点

## 注释要求

- 重要函数应说明功能、参数、返回值和使用方式
- 注释风格统一采用 Google Style
启动检测：
cd ~/piper_ros2
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch piper_gazebo piper_gazebo_realsense.launch
另一个终端再启动检测：
cd ~/piper_ros2
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch piper_vision yolo_vision_tabletop.launch \
  model_path:=/home/duan/piper_ros2/runs/detect/piper_tabletop/weights/best.pt
另一个终端再启动检测：
rqt_image_view /vision/detection_image
2.按这个顺序跑就行：

# 终端 1：不要激活 conda
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_gazebo piper_gazebo_realsense.launch
# 终端 2：也不要激活 conda，直接指定 IK 用 tv 环境
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
export PIPER_PINOCCHIO_PYTHON=/home/duan/.conda/envs/tv/bin/python
roslaunch piper piper_pinocchio_gazebo.launch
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
# 终端 4：发“移动到 salt 上方”的命令
conda deactivate 2>/dev/null || true
source /opt/ros/noetic/setup.bash
source /home/duan/piper_ros2/devel/setup.bash
roslaunch piper_vision move_to_detected_target.launch target_class:=salt