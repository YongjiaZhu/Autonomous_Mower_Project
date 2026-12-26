# Windows + VS Code + Ubuntu-22.04 WSL2 快速开始

本工程面向 Ubuntu 22.04 / ROS2 Humble / Gazebo Fortress。WSL2 需要 WSLg 及可用 OpenGL 才能流畅显示 Gazebo。图形性能、GPU LiDAR 等必须在用户设备现场验证。

## 1. 连接到 Linux 工作环境

- VS Code: `Ctrl+Shift+P` → `WSL: Connect to WSL using Distro...` → `Ubuntu-22.04`。
- 使用 VS Code 远程窗口打开 `/home/<Linux用户名>/robot_projects/mower_415x_humble_ws`，而不是打开 `/mnt/c/...`。
- 推荐在 WSL 内使用 `code .` 打开项目。左下角应显示 `WSL: Ubuntu-22.04`。

## 2. 复制工作空间

如果 ZIP 已经下载到 Windows Downloads，先在 WSL 中建立接收目录：

```bash
mkdir -p ~/robot_projects
cd ~/robot_projects
explorer.exe .
```

会弹出 Windows 资源管理器，地址指向 WSL 文件夹；将 ZIP 从 Windows Downloads 拖到这里，随后在 Linux 终端执行（以本压缩包文件名为准）：

```bash
unzip mower_415x_humble_ws_wsl.zip
cd mower_415x_humble_ws_wsl
code .
```

如果从压缩包解压后在另一层文件夹，请以 `ls` 结果为准。

## 3. 软件与图形检测

```bash
bash scripts/doctor_wsl.sh
```

不满足依赖时先检查系统软件源，安装：

```bash
sudo apt update
sudo apt install -y ros-humble-ros-gz ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-tf2-tools ros-humble-rviz2 \
  python3-colcon-common-extensions python3-rosdep mesa-utils unzip
```

*Ubuntu 官方 ROS 软件源没有配置时，先完成 ROS2 Humble 安装，不要混装其它发行版。*

## 4. 构建与验证

```bash
cd ~/robot_projects/mower_415x_humble_ws_wsl
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
bash scripts/verify_xacro.sh
```

## 5. 启动 Gazebo

```bash
ros2 launch mower_bringup sim.launch.py rviz:=false
```

确认 Gazebo 能显示机器人后，再试 `rviz:=true`。如图形失败，可查看 `glxinfo -B` 和 Gazebo 启动日志。不要直接修改 Mesa 的 GL 版本覆盖值。

新开一个 VS Code 终端：

```bash
source /opt/ros/humble/setup.bash
source ~/robot_projects/mower_415x_humble_ws_wsl/install/setup.bash
ros2 topic list
ros2 topic hz /odom
ros2 topic hz /scan
ros2 topic hz /imu
```

再新开一个终端发布速度：

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.10}, angular: {z: 0.0}}'
```

`Ctrl+C` 停止发布之后，再发送零速度指令：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

## 6. VS Code Tasks

`Ctrl+Shift+P` → `Tasks: Run Task`，可以选择：
- `Mower: build workspace`
- `Mower: validate Xacro`
- `Mower: launch Gazebo (RViz off)`

这些是开发便捷入口，底层依然运行同样的 Linux 命令。

## 7. 常见问题

- **`ros2: command not found`**：执行 `source /opt/ros/humble/setup.bash`，检查 ROS 是否安装。
- **`ign: command not found`**：检查 Fortress 安装以及 `ros-humble-ros-gz`。
- **Gazebo 打开黑窗或崩溃**：检查 WSLg、Windows 显卡驱动和 `glxinfo -B`；在 WSL 下 GPU LiDAR 对渲染支持有要求。
- **构建的包找不到**：`source install/setup.bash`。
- **看不到机器人**：查看 `ros_gz_sim create` 输出和 Gazebo 场景树，确认机器人是否被生成。
- **`/scan` 不更新**：检查世界是否运行、Fortress Sensors 插件以及 Ogre2 GPU 渲染支持。
- **VS Code 在 Windows 终端构建**：确认左下角标记 `WSL: Ubuntu-22.04`，终端为 Bash。

## 8. 研发范围说明

项目模仿 415X 公开外廓和总质量；真实后轮半径、轮距、惯量、轮胎摩擦均为估算。当前版本不包含 SLAM/Nav2 自研算法，它们安排在仿真底座验收之后。源码通过本地语法和文件结构静态验证，不代表已经在你电脑的 ROS2/Gazebo 环境运行成功。
