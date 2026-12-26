# 415X 庭院场景升级包（Humble + Gazebo Fortress）

此补丁在不删除原来 `lawn.sdf` 的前提下，新增 `lawn_garden.sdf`，并升级两级 `sim.launch.py`，使启动参数 `world` 可选择场景。**请停止运行中的 Gazebo 再执行更新。**

## 文件

- `src/mower_gazebo/worlds/lawn_garden.sdf`：24 × 20 m 围栏庭院、分区绿篱（中央 2.2 m 连通口）、六棵树、三处花坛、充电站模型、石板小径、灌木、长凳。
- `src/mower_gazebo/launch/sim.launch.py`：根据世界名选择正确 `.sdf` 路径与 `ros_gz_sim create -world`，园林机器人初始位置 `(0,-5.8,0.012)`。
- `src/mower_bringup/launch/sim.launch.py`：把 `world` 参数传递给底层 Launch。
- `scripts/verify_garden_world.py`：静态检查场景与启动配置。

## 导入与编译

```bash
cd ~/robot_projects/mower_415x_humble_ws
# 安装前请先备份两个已有 launch 文件（保留自己的改动）
cp src/mower_gazebo/launch/sim.launch.py src/mower_gazebo/launch/sim.launch.py.before_garden
cp src/mower_bringup/launch/sim.launch.py src/mower_bringup/launch/sim.launch.py.before_garden

# 将 ZIP 放在 Windows 桌面后，在本工作空间直接覆盖两个 Launch，并新增 SDF
unzip -o /mnt/c/Users/Lanyou/Desktop/mower_415x_garden_upgrade.zip -d .
python3 scripts/verify_garden_world.py
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 两种场景

```bash
# 原有测试场景，不受影响
ros2 launch mower_bringup sim.launch.py world:=lawn rviz:=false

# 新的庭院场景
ros2 launch mower_bringup sim.launch.py world:=lawn_garden rviz:=false
```

**不要同时启动两个 Gazebo 实例使用同一个 `/clock`、`/odom`、`/scan` 话题。切换场景请退出旧实例后重新启动。**

运行后检查：

```bash
ros2 topic list | grep -E 'clock|odom|scan|imu'
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link
```

## 设计与限制

- 原有物理系统、Gazebo Fortress 插件、轮子模型、Bridge 及 sensor topic 均未更改。
- 场景由低多边形原生 SDF 几何构成，免贴图、免额外模型下载，可作为 WSL 初期稳定基线；**还不是照片级高保真渲染**。
- 庭院长度约 24 m，宽度约 20 m，为研究设计尺寸，不是 Husqvarna 官方庭院场景。
- 内部分区在 y=0；x=-1.1 到 x=1.1 之间为 2.2 m 连通通道。
- 充电站目前只是静态物理/视觉模型，尚无充电、对接或电量逻辑；两块草坪没有真实割草操作。
- 石板小径仅有视觉没有碰撞，可避免不必要的悬空和颠簸；树干、花坛、绿篱、围栏有碰撞模型。
- 进入 SLAM 后必须使用 `map_tf:=false`，避免静态 map->odom 和 SLAM TF 发布冲突。
- 如 Gazebo 渲染性能偏低，后续可减少树冠和围栏柱子的视觉几何，不应直接删掉用于激光建图的障碍物碰撞体。
