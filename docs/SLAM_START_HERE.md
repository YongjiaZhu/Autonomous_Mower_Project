# 415X 庭院 SLAM 建图 (Ubuntu 22.04 / ROS2 Humble / Gazebo Fortress)

## 0. 先关掉旧 Gazebo

旧仿真 `ros2 launch mower_bringup sim.launch.py world:=lawn_garden` 默认 `map_tf:=true`。**直接在该仿真上启动 SLAM 会有两个 `map -> odom` 发布者。** 所以先在运行旧 Gazebo 的终端按 `Ctrl+C`，不要同时运行两个仿真。

## 1. 安装依赖

```bash
sudo apt update
sudo apt install -y ros-humble-slam-toolbox ros-humble-nav2-map-server ros-humble-teleop-twist-keyboard ros-humble-rviz2
```

## 2. 解压源码补丁和编译

本包解压到工作空间根目录（不是 src 子目录），新增 `src/mower_slam/` 和辅助脚本，不覆盖旧三个包：

```bash
cd ~/robot_projects/mower_415x_humble_ws
unzip -n /mnt/c/Users/Lanyou/Desktop/mower_415x_slam_upgrade.zip -d .
python3 scripts/verify_slam_upgrade.py
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep mower
```

## 3. 一条命令启动整个系统（终端A）

```bash
cd ~/robot_projects/mower_415x_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mower_slam garden_mapping.launch.py rviz:=true
```

该 Launch 自动启动已有 `lawn_garden` Gazebo、415X 机器人和桥接；显式关闭静态 `map -> odom`；再运行 `slam_toolbox` 异步建图和 RViz2。第一次启动等待十几秒。WSL 窗口负载高时可 `rviz:=false`，稍后手动启动 RViz。

## 4. 检查 SLAM（终端 B）

```bash
source /opt/ros/humble/setup.bash
source ~/robot_projects/mower_415x_humble_ws/install/setup.bash
ros2 lifecycle get /slam_toolbox
ros2 topic info /map
ros2 topic echo /scan --once --field header
ros2 run tf2_ros tf2_echo map odom
```

期望 SLAM lifecycle 为 `active`，`/map` 有发布者，`map -> odom` 有数据且不与静态 TF 冲突。RViz Fixed Frame 应为 `map`，添加 `Map /map`、`LaserScan /scan` 和 RobotModel。若一开始看不到地图，先检查 /clock 和 /scan，再慢速移动。

## 5. 控制机器人探索（终端 C）

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

先用 `z` 降低线速度和角速度，再用 `i` 向前、`j/l` 左右转、`k` 停车、`,` 后退。键盘焦点必须在 teleop 终端。**没有避障控制器，请慢速操作并在碰到围栏/树木前停车**。尽量探索南半区和北半区，中央绿篱 x≈0 的开口可连通两区。地图随着移动逐渐出现黑色障碍线与灰/白占用栅格。

## 6. 保存地图（终端 D）

```bash
cd ~/robot_projects/mower_415x_humble_ws
bash scripts/save_garden_map.sh
ls -lh maps/
```

生成带时间戳的 `maps/garden_*.pgm` 与 `maps/garden_*.yaml`。如果仅想先看效果，完整探索一片区域后就可以保存第一版地图。为了后续重启继续 SLAM 建图，后续还可以调用 `slam_toolbox` 序列化 posegraph 服务。

## 7. 出错排查

- `/map` 没有发布：检查 `ros2 lifecycle get /slam_toolbox` 是 active、`/scan` 有数据、`map -> odom` 由 slam_toolbox 发布。
- RViz Map 提示无变换：必须由 slam_toolbox 发布 map->odom，Gazebo 发布 odom->base_link，robot_state_publisher 发布 base_link->laser_link。
- 日志有 extrapolation into future/past：先检查 `/clock`、每个节点 `use_sim_time`，不要在仿真运行时重置时间；之前观察到的负时间差需要特别留意。
- 性能慢：先 `rviz:=false`，减少 Gazebo 可视化负载；只用 Gazebo GUI 也能遥控并保存地图。不要盲目修改物理时间步长。
- 看不到 SLAM 地图变化：机器人必须移动，静止时不会逐步绘制整个庭院。

### 不建议并行启动旧静态 map->odom 的原因

此前工程提供 `map_tf` 运行参数，静态发布只用于没有定位时的模型可视化。建图期间由 slam_toolbox 负责 `map -> odom`，因此 **`map_tf:=false` 是必要条件**。
