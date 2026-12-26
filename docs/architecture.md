# 第一周仿真结构、坐标与运行接口

## 软件流

1. Launch 用 `xacro.process_file()` 将源码展开为 URDF 字符串，并写入临时 URDF 文件。
2. `robot_state_publisher` 使用展开后的描述：固定关节进入 `/tf_static`，活动关节根据 `/joint_states` 进入 `/tf`。
3. `ros_gz_sim create -file` 将展开后 URDF 放入 Fortress `lawn` 世界。
4. Gazebo DiffDrive 订阅 `/cmd_vel`，输出 `/mower/odometry` 与 `/mower/odom_tf`；Gazebo JointStatePublisher 输出 `/mower/joint_state`。
5. `ros_gz_bridge` 将以上消息转换为 ROS `/odom`、`/tf`、`/joint_states`；同时将激光 `/scan`、`/imu` 和 `/clock` 输入 ROS。
6. `tf2_ros/static_transform_publisher` 仅在本阶段发布 `map→odom` 单位变换。
7. RViz2 订阅 ROS TF、`/robot_description`、`/scan`。

## TF 树

```
map           # first-week-only static identity transform
  └── odom    # frame_id from DiffDrive, Gazebo simulation odometry
      └── base_link   # child_frame_id from DiffDrive
          ├── left_drive_wheel_link         # from joint_states + RSP
          ├── right_drive_wheel_link        # from joint_states + RSP
          ├── left_caster_swivel_link       # from joint_states + RSP
          │   └── left_caster_wheel_link    # from joint_states + RSP
          ├── right_caster_swivel_link
          │   └── right_caster_wheel_link
          ├── imu_link                     # fixed from RSP
          └── laser_link                   # fixed from RSP
```

### 防止 TF 冲突

- Gazebo 不应另开 pose publisher 输出另一条 `odom→base_link`。
- `robot_state_publisher` 只通过 `/joint_states` 发布可动轮子的关节运动，并发布固定传感器框架。
- 加 AMCL 后执行 `ros2 launch mower_bringup sim.launch.py map_tf:=false`，改由 AMCL 输出 `map→odom`。
- 如后期由 `robot_localization` 发布 `odom→base_link`，须关闭 DiffDrive 的 TF 桥接或者重映射，不允许两个发布者。

## 质量与惯量模型

- 官方 9.70 kg 重量由物理连杆合计；视觉外壳 Mesh 不重复增加质量。
- 8.28 kg 主体的对角惯量采用包络长方体公式；两驱动轮与从动轮采用均匀圆柱公式。
- 前轮为双自由度脚轮 (yaw swivel + wheel roll)，是有效简化，不表示原厂支撑结构的实际几何和悬挂机构。
- LiDAR 是研究机加装，并非 415X 出厂传感器。

## 一阶段限制

没有厂商 CAD / 分部件称重 / 动力学测试，无法真实拟合碰撞外形、轮地草地力学、橡胶形变、惯量张量和电机电流闭环。运行成功也不代表动力学与厂家实机一致。
