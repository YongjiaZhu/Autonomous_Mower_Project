# 415X TARE-2D：独立二维分层图优化探索规划器

> 类型：借鉴 TARE (RSS 2021) 局部/全局层级框架与 FUEL (IEEE RA-L 2021) 增量探索信息维护的**二维重新实现**，不是作者的官方源码/论文复现，也不宣称论文所述的效率增益。仅限 Gazebo 仿真研究，尚未在你的 WSL2 系统端到端验证。

## 设计目标

- **局部细地图**：直接处理 SLAM Toolbox `/map`，基于已知空闲区、已知障碍物和保守净空选候选视点。
- **增量探索图**：将全图按 1.25m 区块分组，仅重新索引发生变化及相邻的区块，保留可追踪节点 ID。
- **全局顺序优化**：以安全区域 Dijkstra 距离剔除隔墙的点，近似全局路线（最近邻/2-opt）排序，优先兼顾高可见未知信息与低行驶成本。
- **局部路径执行**：每个目标先请求 Nav2 `/compute_path_to_pose` 验证可达，再用 `/navigate_to_pose` 执行；控制与避障由 Nav2 全局代价地图、局部代价地图、DWB 负责。
- **安全及失败处理**：雷达/地图超时暂停，Nav2 路径规划拒绝暂时拉黑，运动停滞取消当前目标，不会盲目倒车，也不会将 2.3% 的初始地图当作已完成。
- **完成候选**：只有 ROI 已观测比例达到设定阈值且持续没有安全候选才标记 `COMPLETE_CANDIDATE`，不等于几何地图质量已验证，需要人工审查。

## 与旧版 V6.1 的关系

这是一套独立包 `mower_tare2d`，不会覆盖 `src/mower_exploration`。启动脚本调用现有 `mower_exploration/fast_mapping.launch.py` 带 `autostart:=false`（旧 Frontier 不运动），同时只启动一个新 TARE-2D 探索器。

**不要同时调用** `/exploration/start` 和 `/tare2d/start`，因为两个探索器会争夺 Nav2 的同一个导航 action。新版用的进度主题是 `/tare2d/progress` 而不是 `/exploration/progress`。

## 安装

1. 停掉原先 Gazebo、SLAM、Nav2 和 RViz2，且保存之前的 maps 目录。
2. 下载 ZIP 到 Windows 桌面，将其解压到工作空间根目录：

```bash
cd ~/robot_projects/mower_415x_humble_ws
mkdir -p backups
touch backups/COLCON_IGNORE
unzip -o /mnt/c/Users/Lanyou/Desktop/mower_415x_tare2d_exploration.zip -d .
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mower_tare2d --base-paths src
source install/setup.bash
```

3. **首次运行先检查地图及避障，不自动运动**：

```bash
bash scripts/start_tare2d_mapping.sh autostart:=false show_rviz:=true
```

4. 第二个终端检查地图、激光和局部代价地图：

```bash
source /opt/ros/humble/setup.bash
source ~/robot_projects/mower_415x_humble_ws/install/setup.bash
ros2 node list | grep -E 'slam_toolbox|bt_navigator|mower_tare2d_explorer'
ros2 topic info /map
ros2 topic info /scan
ros2 topic info /local_costmap/costmap
```

5. RViz2 的 Fixed Frame 设为 `map`；显示 `/map`、`/scan`、`/local_costmap/costmap` 和机器人模型，确认花坛在雷达及局部代价地图上能被识别。确认没有与花坛接触后在第三终端开始探索：

```bash
ros2 service call /tare2d/start std_srvs/srv/Trigger '{}'
ros2 topic echo /tare2d/progress --once --full-length
```

以后验证可靠后自动开始：

```bash
bash scripts/start_tare2d_mapping.sh autostart:=true show_rviz:=true
```

**紧急停止自主探索**（只请求取消当前 Nav2 目标，不是独立硬件急停）：

```bash
ros2 service call /tare2d/stop std_srvs/srv/Trigger '{}'
```

## 重要话题

| 主题 | 类型 | 说明 |
| --- | --- | --- |
| `/tare2d/progress` | std_msgs/String (JSON) | 状态、Frontier tile、目标统计、地图面积等 |
| `/tare2d/goal` | geometry_msgs/PoseStamped | 最近导航目标 |
| `/tare2d/graph_markers` | visualization_msgs/MarkerArray | 规划器选中的全局候选点，可在 RViz 添加 MarkerArray |
| `/map` | nav_msgs/OccupancyGrid | SLAM Toolbox 输出 |
| `/scan` | sensor_msgs/LaserScan | 2D LiDAR 输入 |

地图自动保存：`maps/tare2d_latest.pgm/yaml`，结束或手动停止保存 `tare2d_partial`，满足完成候选条件后保存 `tare2d_complete_candidate`。

## 明确的安全边界

- 先前曾出现地图仅有 58 个满足净空要求的安全单元、雷达地图呈放射状、机器人贴着花坛的情况；这是 SLAM/传感器/代价地图问题，**不能靠更换探索策略保证解决**。
- 规划器只允许目标落在已知空闲区域；障碍物净空由预筛选保证，Nav2 在最终路径规划中还会做 footprint/costmap 检查。未知区域不会被当作可安全穿过的捷径。
- 不会自动生成不受导航器约束的 `/cmd_vel`；不会强行倒车脱困。
- 默认净空 0.49m 是依据目前 V6 的 Nav2 footprint 几何所作的仿真起始估计，换车型必须重新计算、验证。
- 如果 `/local_costmap/costmap` 对花坛没有标记障碍，严禁在真实硬件上测试，先修雷达高度、碰撞体与障碍层。
- 不具备紧急制动硬件链；真实割草机还需要独立的急停/碰撞传感器机制。

## 性能对比方法

与 V6 保持同一庭院、相同起点和 SLAM/导航参数，在至少 3 次独立运行中记录：

- 达到地图已观测率 50%、75%、85% 的时间。
- Nav2 目标成功率与 `planner_rejections`。
- 地图已知面积增长（m²/min）、路径长度、重复经过已知区域的次数。
- 花坛接触/碰撞次数；中央通道是否能被安全跨越。
- 建图完成后，人工检查围栏、树篱、花坛边界和地图连通性。

`ROI` 是按用户原来工程在 `map` 坐标系中近似 `x∈[-12,12], y∈[-4.2,15.8]`，如果仿真世界尺寸、出生点改变，要修改配置。ROI 观测率不能替代地图质量验证。

## 论文出处

- Cao et al., *TARE: A Hierarchical Framework for Efficiently Exploring Complex 3D Environments*, RSS 2021: https://roboticsproceedings.org/rss17/p018.html
- Zhou et al., *FUEL: Fast UAV Exploration Using Incremental Frontier Structure and Hierarchical Planning*, IEEE RA-L 2021: https://github.com/HKUST-Aerial-Robotics/FUEL
