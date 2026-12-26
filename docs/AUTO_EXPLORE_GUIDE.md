# 415X 自主 Frontier 探索建图 — ROS2 Humble + Gazebo Fortress

> 这是模拟环境下的研究版。升级包仅新增 `mower_exploration`，依赖已可正常运行的 `mower_slam`、Nav2 Humble 和 Gazebo 场景。**启动时处于未激活状态，需手动调用 `/exploration/start` 才会开始运动。**

## 一、为什么要做两层？

- **SLAM Toolbox**：激光雷达与里程计→地图 `/map`、TF `map→odom`。此组件不负责驱动机器人。
- **Nav2**：使用全球/局部 Costmap、A* 导航插件、DWB 局部控制，接收导航目标并发布 `/cmd_vel`。
- **Frontier Explorer**：从 `/map` 提取已知/未知边界，寻找 **已知自由、与机器人连通、距障碍有余量** 的观测位姿，再把目标发送给 Nav2 的 `/navigate_to_pose`。导航失败自动跳过，达到上限自动停止。

这是**SLAM 自主探索建图**，不是覆盖式割草。后者需要另外开发 Coverage Path Planning。

## 二、安装（仅首次）

停止旧 Gazebo、旧 SLAM、旧键盘 teleop，防止多个 `/cmd_vel` 和 `map→odom` 发布者冲突。将下载的 `mower_415x_auto_explore_upgrade.zip` 存于 Windows 桌面后，进入 Ubuntu WSL VS Code 终端：

```bash
cd ~/robot_projects/mower_415x_humble_ws
unzip -n /mnt/c/Users/Lanyou/Desktop/mower_415x_auto_explore_upgrade.zip -d .
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-nav2-map-server \
  python3-numpy python3-yaml
python3 scripts/verify_explore_upgrade.py
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep -E 'mower_slam|mower_exploration'
```

只创建新包、文档和检查程序，不覆盖已成功运行的三个原有包。

## 三、启动（终端 A）

```bash
cd ~/robot_projects/mower_415x_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mower_exploration auto_explore.launch.py rviz:=false
```

此命令调用既有 `garden_mapping.launch.py` **只启动一套 Gazebo**，该 launch 已设置 `map_tf:=false`，SLAM 唯一发布 `map→odom`，之后延迟启动 Nav2 Navigation（`navigation_launch.py`，不启动 AMCL/Map Server）和探索决策节点。**先等 25～40 秒。**

降低 WSL 显卡压力：先使用 `rviz:=false`。确认导航栈正常后再开 RViz。

## 四、启动后必须进行的验收（终端 B）

```bash
source /opt/ros/humble/setup.bash
source ~/robot_projects/mower_415x_humble_ws/install/setup.bash
ros2 node list | grep -E 'slam_toolbox|planner_server|controller_server|bt_navigator|mower_frontier_explorer'
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 action list | grep navigate_to_pose
ros2 topic echo --once /map --field info
```

要求 Nav2 生命周期为 `active [3]`，存在 `/navigate_to_pose`，`/map` 正常；不要使用 `ros2 lifecycle get /slam_toolbox` 来判断当前项目中的 SLAM Toolbox 状态。

建议**先在 RViz 发一个已知空白区域内、离机器人约 1 米的小目标**进行 Nav2 基线试运行，确认能避障和停止，再启用无人值守探索。如果无法完成单目标导航，先调 Nav2 速度、Footprint、Costmap 或 TF，不要启动自动探索。

## 五、自动探索（终端 C）

**确认周围无遮挡、Gazebo 未暂停、RViz 目标点导航已通过测试后**：

```bash
ros2 service call /exploration/start std_srvs/srv/Trigger '{}'
```

然后查看探索日志，或新开终端：

```bash
ros2 topic echo /exploration/status
ros2 topic echo /exploration/goal --field pose.position
```

停止探索：

```bash
ros2 service call /exploration/stop std_srvs/srv/Trigger '{}'
```

停止指令会要求 Nav2 取消当前导航目标。Gazebo 仿真环境中可视情况额外使用其“暂停”按钮。不要同时运行 `teleop_twist_keyboard` 和自主导航，以免两个客户端同时向 `/cmd_vel` 写入速度命令。

## 六、RViz2 可视化（可选，另外开终端）

```bash
source /opt/ros/humble/setup.bash
source ~/robot_projects/mower_415x_humble_ws/install/setup.bash
rviz2 --ros-args -p use_sim_time:=true
```

设置 Fixed Frame=`map`，添加 Map Topic=`/map`、Reliability=`Reliable`、Durability=`Transient Local`，添加 LaserScan Topic=`/scan`、Reliability=`Best Effort`。想看下一个目标，添加 `Pose`，Topic 选 `/exploration/goal`。保存 RViz Config 可避免重启后重新设置。

## 七、停止探索并保存地图

先等探索目标执行完或发送 Stop 请求，确保 Gazebo+SLAM 仍运行，执行：

```bash
cd ~/robot_projects/mower_415x_humble_ws
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/garden_auto_frontier_v1
ls -lh maps/garden_auto_frontier_v1.*
```

此操作保存 `.pgm` 和 `.yaml` 地图（不等于保存 SLAM Toolbox 的 posegraph）。需要继续建图应单独保存 SLAM posegraph。

## 八、参数、局限与常见故障

- `src/mower_exploration/config/explorer_params.yaml`：每个目标的超时 100 秒，总探索时间最多 45 分钟，最多 120 个目标/9 次失败；可根据 WSL 仿真速度调整。
- `src/mower_exploration/config/nav2_explore_overrides.yaml`：限速 0.16m/s，规划器禁止穿越未知栅格，局部代价地图订阅 `/scan`，物理轮廓 0.68×0.51m（加入安全余量），膨胀半径 0.5m。这些是研究阶段保守参数，不是已验证的真实 415X 机械数据。
- 探索器对未知区域或被判定为障碍的栅格保守处理。`NO REACHABLE SAFE FRONTIERS` 可能说明探索完成、雷达盲区、地图噪声、通道太窄或算法暂时找不到路径，不能视为 100% 覆盖。
- 你前面出现的地图“放射状/散点”现象可能意味着 LiDAR 噪声、坐标或 SLAM 质量不足，**应在可靠建图和单目标导航通过后再长时间自主探索**。
- 如果 WSL2 冻结，优先关闭独立 RViz（继续 Gazebo+SLAM+Nav2）、检查 `ros2 topic hz /clock`、`free -h`，并减小仿真分辨率；避免多个 Gazebo 窗口。
- 若 `Goal ... failed`，先看 `planner_server` 与 `controller_server` 日志。导航栈启动成功不保证自动导航可执行。
- 出现 `Package mower_exploration not found`：当前终端 `source install/setup.bash`；若源码存在但包不存在就 `colcon build --symlink-install`。
- 如果 Nav2 日志说 `nav2_navfn_planner/NavfnPlanner` 插件加载失败，请给出具体日志；运行中的 Humble 插件名应与安装版本一致，不要把 Jazzy 插件名直接混用。

## 九、软件结构

```
frontiers.py         — 地图栅格处理、已知安全区域、连通性、Frontier 候选评分
explorer_node.py     — ROS2 服务（启动/停止）、TF、Nav2 Action、超时与失败恢复
nav_params.py        — 根据本机 Humble nav2_bringup 参数模板合并研究版覆盖配置
config/*.yaml        — 探索和导航参数
launch/*.launch.py   — Gazebo+SLAM+Nav2+探索器一键集成
```

> 本包已进行离线 Python/YAML 静态检查和 Frontier 单元测试，但**尚未在你的 WSL2/Gazebo Fortress/Nav2 运行环境进行端到端验证**，实机/仿真参数仍需迭代，不应预先宣称完全自主探索已经成功。
