# 基于现代 C++17 与 ROS2 Humble 的智能割草机器人全覆盖规划、增量避障与抗滑移鲁棒控制系统

<p align="center">
  <img src="images/01_golden_yard_3d_overview.png" width="850">
</p>

<p align="center">
  <b>图 1  Gazebo Fortress 黄金测试庭院（10 m × 8 m）三维闭环自主割草仿真场景</b>
</p>

<p align="center">
场景包含 Husqvarna 415X 差速割草机器人、西南角充电基站（Dock）、中央绿篱窄门通道（Hedge Gate，宽 1.8 m）、东南石砌花坛（Flowerbed）、东北园林长椅及西北苹果树冠（模拟 RTK-GNSS 遮挡退化区）。
</p>

<p align="center">
  <img src="images/02_mower_415x_closeup_mowing.png" width="850">
</p>

<p align="center">
  <b>图 2  415X 割草机器人三维实体模型近景跟踪视角（610 × 450 mm 非圆底盘 + 前置 2D 激光雷达 + 后驱动轴偏置）</b>
</p>

---

## 1. 项目简介

本项目面向庭院自主割草机器人在**非圆异形底盘窄道通行、湿滑草坪侧滑扰动、树冠遮挡 RTK 定位退化以及刀盘硬件级安全联锁**等实际落地痛点，基于 **Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 与 Modern C++17** 构建了一套完整的 **软件在环（SIL）自主规控系统**。

核心算法层解耦为零 ROS 依赖的纯 C++17 动态库 **`libmower_core.so`**（仅依赖 `Eigen3` 与 STL，开启 `-O3 -Wall -Wextra -Wpedantic`），上层通过 **`rclcpp_lifecycle::LifecycleNode`** 与 **多线程隔离 `CallbackGroup`** 实现 20 Hz 实时控制回路与 50 Hz 独立安全看门狗治理：

- **精确几何建模与混合全覆盖规划**：显式补偿 `610 × 450 mm` 矩形底盘后轮驱动轴偏置（`-0.190 m`）与前置激光雷达安装杆臂（`+0.100 m`），基于线性时间 $O(N)$ 精确欧氏距离变换（EDT）构建双层碰撞检测地图；融合 **BCD 拓扑细胞分解 + 1 圈沿边轮廓割草（Headland Contour）+ `2-opt` TSP 跨区调度**，使跨区空驶路径缩短 **18.12%**，在黄金庭院实现 **97.47%** 闭环实割覆盖率（零碰撞、零误触发硬停）。
- **毫秒级增量重规划与矩形足迹避障**：集成 **`D* Lite` 局部增量修复**（`0.22 ~ 0.38 ms`）与 **`DWA` 精确有向矩形足迹 + 制动距离安全滤波**（`0.091 ms`），解决突发障碍封堵绿篱窄门时的在线绕障。
- **手写稀疏 ADMM `QP-MPC` 与科研迁移 `DOB` 抗滑移控制**：以 `Eigen::SimplicialLDLT` 稀疏算子分裂求解器替代传统 Python `SciPy` 非线性优化，单步求解均值 **0.054 ms**（Gazebo 多进程负载下 **0.130 ms / WCET 0.821 ms**，提速 **85× ~ 200×**）；将作者发表于 *Ocean Engineering* 的无人艇状态—扰动观测思想工程化迁移为 **集总滑移扰动观测器（DOB）与蟹行角（Crab-Angle）前馈补偿**，在 `0.05 m/s` 湿草侧滑与 `50 ms` 执行延迟下将跟踪 RMSE 由 **0.038 m 降至 0.005 m（降低 86.8%）**。
- **5 维多源融合 `2D EKF` 与 9 状态安全联锁机**：融合 `100 Hz` IMU（在线标定陀螺零偏）、轮速计与模拟 RTK，采用 $\chi^2$ NIS 马氏门限剔除多径野值，在 **30 s 树冠 RTK 完全失锁**下将漂移控制在 **0.274 m** 内并出树冠瞬时收敛至 **0.016 m**；`50 Hz` 安全监控器在近距 `< 0.24 m`、机身倾角 `> 24°` 或通信超时 `< 1` 控制周期内瞬时切断刀盘电机并执行倒车脱困。

---

## 🎬 项目动态演示与关键场景短视频

<table>
  <tr>
    <td align="center" width="50%">
      <img src="images/demo_gazebo_3d_mowing.gif" width="420"><br>
      <b>动态演示 1：Gazebo Fortress 3D 庭院闭环自主割草</b>
    </td>
    <td align="center" width="50%">
      <img src="images/demo_avoid_and_rtk.gif" width="420"><br>
      <b>动态演示 2：窄门突发障碍 D* Lite/DWA 绕行 + 瞬时断刀 + 树冠 RTK 失锁</b>
    </td>
  </tr>
</table>

高清 MP4 完整演示视频（存放在 [`videos/`](videos/) 目录）：

- ▶️ [点击查看演示视频 1：Gazebo Fortress 3D 黄金庭院全局自主割草闭环（MP4）](videos/01_gazebo_3d_golden_yard_mowing.mp4)
- ▶️ [点击查看演示视频 2：415X 割草机近景轨迹跟踪与转弯姿态控制（MP4）](videos/02_gazebo_3d_closeup_tracking.mp4)
- ▶️ [点击查看演示视频 3：突发障碍 D* Lite / DWA 绕行、单周期安全断刀与树冠 RTK 失锁 EKF 融合（MP4）](videos/03_key_highlights_avoid_and_rtk.mp4)

---

## 2. 开发环境与工程边界说明

| 项目 | 配置 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS（WSL2 / Native Linux） |
| 机器人中间件 | ROS 2 Humble Hawksbill（`LifecycleNode` + `MultiThreadedExecutor`） |
| 物理仿真引擎 | Gazebo Fortress（Ignition Gazebo 6 + `ros_gz_bridge`） |
| 机器人模型 | Husqvarna Automower 415X（`610 × 450 mm` 差速底盘 + 2D LiDAR + IMU） |
| 核心编程语言 | Modern C++17（核心规控与状态估计库 `mower_core`）、Python 3.10（建图探索辅助包） |
| 数学与测试工具链 | Eigen3、CMake、colcon、GoogleTest（9 套单测）、AddressSanitizer / UBSan、GitHub Actions CI |

> **工程边界说明（SIL Simulation Disclaimer）**：当前项目在 Gazebo Fortress 物理仿真与 C++17 软件在环（SIL）注入环境下完成全链路闭环验证（含模拟湿草侧滑扰动、50 ms 执行机构延迟、多径 GPS 野值、30 s 树冠 RTK 失锁以及 320 ms 慢回调阻塞故障注入）。文中所列跟踪误差与耗时为当前硬件与 SIL 仿真测试结果，实机草坪部署仍需结合具体底盘电机死区、RTK 天线杆臂及草皮阻力特性做进一步标定。

---

## 3. 系统分层架构与工业安全状态机

### 3.1 零 ROS 依赖核心库与 ROS 2 多线程实时节点架构

```mermaid
flowchart TD
    subgraph SIM["Gazebo Fortress 物理仿真层 (golden_yard / lawn_garden)"]
        GZ["415X URDF/Xacro 物理模型<br/>DiffDrive + 2D LiDAR (+0.10m) + 100Hz IMU"]
        BR["ros_gz_bridge + REP-105 TF<br/>(map -> odom -> base_link -> laser_link)"]
        GZ --> BR
    end

    subgraph ROS["ROS 2 Humble 实时节点治理层 (mower_pnc_cpp)"]
        LC["rclcpp_lifecycle::LifecycleNode<br/>(Unconfigured -> Inactive -> Active)"]
        CG1["CallbackGroup 1: MutuallyExclusive<br/>高频传感器接入 (/scan, /odom, /imu)"]
        CG2["CallbackGroup 2: MutuallyExclusive<br/>20 Hz 实时规控闭环定时器"]
        CG3["CallbackGroup 3: MutuallyExclusive<br/>50 Hz 独立硬件看门狗与断刀联锁"]
        LC --> CG1
        LC --> CG2
        LC --> CG3
    end

    subgraph CORE["纯 C++17 零 ROS 依赖核心算法库 (libmower_core.so)"]
        MAP["GridMap + O(N) 精确欧氏距离变换 EDT<br/>虚拟禁区 Keepout + 双层矩形足迹碰撞检测"]
        COV["BcdCoveragePlanner + 沿边轮廓割草<br/>+ A* & 2-opt TSP 跨区调度 + 0.025m 覆盖审计"]
        LOC_P["D* Lite 增量重规划 (0.32ms)<br/>+ DWA 矩形足迹制动安全滤波 (0.09ms)"]
        CTRL["手写稀疏 ADMM QP-MPC (0.054ms)<br/>+ OE 迁移集总扰动观测器 DOB 蟹行角补偿"]
        EKF["5 维非线性 2D EKF 融合定位<br/>[px, py, yaw, v, bg] + NIS 马氏野值门限"]
        SAFE["9 状态 SafetySupervisor<br/><1 周期断刀联锁 / 倒车脱困 / 低电返航续割"]
    end

    BR --> CG1
    CG1 --> EKF
    CG1 --> MAP
    MAP --> COV
    COV --> LOC_P
    EKF --> CTRL
    LOC_P --> CTRL
    CG2 --> CTRL
    CG3 --> SAFE
    SAFE -->|"cmd_vel + blade_enable"| GZ
```

### 3.2 九状态安全联锁与任务监控状态机（`SafetySupervisor`）

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> NORMAL_MOW: Lifecycle Activate & 任务装载
    NORMAL_MOW --> TRANSIT: 跨分区 A* 转移 (自动关停刀盘)
    TRANSIT --> NORMAL_MOW: 到达目标分区起点 (恢复刀盘)
    NORMAL_MOW --> LOCAL_AVOID: 前置雷达 < 0.58m (瞬时断刀 + D* Lite/DWA 绕障)
    LOCAL_AVOID --> NORMAL_MOW: 障碍距离 > 0.72m 迟滞恢复
    NORMAL_MOW --> RTK_DEGRADED: 树冠遮挡 EKF std > 0.18m (限速 70% 保精度)
    RTK_DEGRADED --> NORMAL_MOW: RTK 重捕获收敛
    NORMAL_MOW --> LOW_BAT_RETURN: 电量 < 20% (记录断点 -> 关刀返航充电)
    LOW_BAT_RETURN --> NORMAL_MOW: 充电 >= 95% 断点续割
    LOCAL_AVOID --> RECOVERY_BACKUP: 前置雷达 < 0.24m (断刀 + 安全倒车脱困)
    RECOVERY_BACKUP --> LOCAL_AVOID: 脱困完成重新增量规划
    NORMAL_MOW --> EMERGENCY_STOP: 倾角 > 24° / 传感器或控制看门狗超时 (<1周期锁死刀盘)
```

---

## 4. 核心算法验证与量化基准评测

完整评测程序位于 [`src/mower_pnc_cpp/src/run_enterprise_benchmarks.cpp`](src/mower_pnc_cpp/src/run_enterprise_benchmarks.cpp)，一键复现报告输出至 [`docs/benchmarks/ENTERPRISE_BENCHMARK_REPORT.md`](docs/benchmarks/ENTERPRISE_BENCHMARK_REPORT.md)。

### 4.1 拓扑 BCD + 沿边轮廓 + `2-opt` 全覆盖规划与闭环覆盖审计

<p align="center">
  <img src="images/04_coverage_route_and_heatmap.png" width="880">
</p>

<p align="center">
  <b>图 3  黄金庭院（10 m × 8 m）BCD 分块 + 沿边割草 + 2-opt 跨区调度路径（左）与 0.22 m 刀盘闭环实割覆盖热力图（右）</b>
</p>

针对原版基线因未考虑前置雷达 `+0.100 m` 安装杆臂而在 `22.6 s` 误触发 `0.40 m` 硬急停（实际覆盖率仅 `0.73% ~ 10.70%`）的致命缺陷，升级系统统一在 C-Space 与前向雷达坐标系下完成精确几何校验，并利用 `2-opt` 局部搜索优化跨区访问序列：

| 评测指标 | 旧版 Python 基线 (`result.json`) | 升级后 C++17 `mower_core` 系统 | 提升幅度 / 收益 |
|---|---|---|---|
| 全庭院 `A*` 搜索（`24m × 20m @ 0.05m`） | `15.882 ms` | **`3.039 ms`** | **提速 5.23×** |
| 黄金庭院 `A*` 搜索（`10m × 8m @ 0.05m`） | — | **`0.356 ms`** | **亚毫秒级** |
| 跨分区空驶转移总长（`golden_yard`） | 贪心最近邻：`35.454 m` | **`2-opt` TSP：`29.029 m`** | **空驶减少 18.12%** |
| 任务闭环终态 | `aborted`（`22.6 s` 触发雷达硬停） | **`completed`（0 碰撞，0 中断）** | **全流程稳定闭环** |
| 理论规划覆盖率 / **闭环实割覆盖率** | `97.60%` / **`0.73% ~ 10.70%`** | **`99.52%` / `97.47%`** | **闭环真覆盖（`9.61 min`）** |

---

### 4.2 稀疏 ADMM `QP-MPC` 与科研迁移 `DOB` 蟹行角湿草抗滑移控制

<p align="center">
  <img src="images/05_dob_slip_latency_ablation.png" width="880">
</p>

<p align="center">
  <b>图 4  湿草侧滑（0.05 m/s）+ 坡度偏航扰动 + 50 ms 延迟下轨迹跟踪消融实验与 C++17 亚毫秒求解耗时对比</b>
</p>

在横向误差动力学中显式引入离散集总扰动观测器（Lumped DOB）在线估计侧向滑移速度 $\hat{d}_{\text{lat}}$ 与偏航扰动 $\hat{d}_{\omega}$，并通过蟹行角参考偏置 $e_{\theta,\text{ref}} = -\mathrm{atan2}(\hat{d}_{\text{lat}}, v_r)$ 消除传统 MPC 航向惩罚项与抗侧滑偏角之间的稳态冲突：

| 控制器方案 | 横向跟踪 RMSE (m) | 最大误差 Max (m) | Mean 耗时 (ms) | P95 (ms) | P99 (ms) | WCET (ms) |
|---|---|---|---|---|---|---|
| 旧版 Python `SciPy L-BFGS-B` MPC | 理想无扰 `0.0055`（高速发散） | — | `3.294 ~ 11.710` | — | — | `> 15.0` |
| **C++17 Anti-Windup PID** | `0.039` | `0.091` | `< 0.001` | `< 0.001` | `0.001` | `0.007` |
| **C++17 稀疏 QP-MPC（无 DOB）** | `0.038` | `0.056` | `0.055` | `0.188` | `0.260` | `0.306` |
| **C++17 稀疏 QP-MPC + DOB 蟹行角补偿** | **`0.005`（-86.8%）** | **`0.007`** | **`0.054`** | **`0.145`** | **`0.240`** | **`0.442`** |
| **Gazebo Fortress 多进程在线实测（QP-MPC + DOB）** | — | — | **`0.130`** | **`0.312`** | **`0.501`** | **`0.821`（提速 85×+）** |

---

### 4.3 5 维 `2D EKF` 多源融合定位：多径野值剔除与 30 s 树冠 RTK 失锁保持

<p align="center">
  <img src="images/06_ekf_30s_tree_rtk_blackout.png" width="880">
</p>

<p align="center">
  <b>图 5  5 维 2D EKF 轨迹融合、卡方 NIS 马氏距离多径野值剔除、30 s 树冠 RTK 完全遮挡误差包络与陀螺零偏在线收敛曲线</b>
</p>

状态向量定义为 $\mathbf{x} = [p_x, p_y, \psi, v, b_g]^\top$。在 `t = 28 s ~ 58 s` 模拟进入浓密树冠导致 RTK-GNSS 完全中断 30 秒，滤波器依靠在线标定出的 IMU 陀螺零偏（估计值 `0.0154 rad/s` vs 真值 `0.0150 rad/s`）与轮速计推算，将 30 秒盲区最大漂移抑制在 **`0.274 m`** 以内，同时基于 $\chi^2_{0.99}$ 门限（`9.21`）成功拦截全部 **14 次** `> 1.5 m` 多径跳变野值，驶出树冠后单帧重捕获收敛至 **`0.016 m`**。

---

### 4.4 突发窄门封堵：`D* Lite` 增量重规划 + `DWA` 矩形足迹绕障 + 单周期断刀联锁

<p align="center">
  <img src="images/07_dstar_dwa_dynamic_avoid.png" width="880">
</p>

<p align="center">
  <b>图 6  中央绿篱窄门突发障碍增量重规划（D* Lite 0.323 ms）+ DWA 610×450 mm 矩形底盘包络绕行与刀盘安全切断时序</b>
</p>

当割草机接近中央绿篱窄门、`t = 2.0 s` 左侧突发障碍物阻断原全局路径时：
1. **`SafetySupervisor`** 检测到前置雷达距离低于 `0.58 m`，在 **`< 1` 个控制周期（`< 20 ms`）** 内进入 `LOCAL_AVOID` 模式，立即下发 `blade_enable = false` 切断刀盘电机（红色轨迹段）并启动线性降速；
2. **`D* Lite`** 仅局部更新受影响栅格顶点，在 **`0.323 ms`** 内生成右侧无碰撞绕行路径；
3. **`DWA`** 对 `610 × 450 mm` 有向矩形底盘四角进行精确扫掠碰撞校验，平滑引导机身穿过右侧剩余通道；
4. 驶离障碍超过 `0.72 m` 迟滞门限后自动恢复刀盘作业（绿色轨迹段），并平稳驶入西北树冠 RTK 遮挡区。

---

## 5. 软件工程质量保障与实时性故障注入压测

- **单元测试与内存安全消毒**：`mower_core` 配备 **9 套 `GoogleTest` 单元测试**（覆盖 `GridMap/EDT`、`A*`、`D* Lite`、`DWA`、`BCD + 2-opt`、稀疏 `QP Solver`、`QP-MPC + DOB`、`2D EKF`、`SafetySupervisor`），全量通过 `colcon test` 以及 **`AddressSanitizer + UndefinedBehaviorSanitizer`（`-fsanitize=address,undefined`）零内存泄漏、零越界校验**。
- **多线程慢回调故障注入压测**：在 Gazebo 实时闭环运行期间，通过 `/mower/inject_slow_callback_ms` 向辅助回调注入 **`320 ms` 线程阻塞故障**（远超 `20 Hz` 控制周期 `50 ms` 预算）；得益于 4 线程 `MultiThreadedExecutor` 与 3 组 `MutuallyExclusive` `CallbackGroup` 隔离，20 Hz 控制主回路与 50 Hz 安全看门狗 **`deadline_missed = 0`**。
- **持续集成（CI）**：配置 [`.github/workflows/ros2_ci.yml`](.github/workflows/ros2_ci.yml)，自动在 `ros:humble-ros-base` 容器中执行编译、单元测试与基准回归校验。

---

## 6. 快速开始（Quick Start）

### 6.1 编译与运行全量单元测试

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select mower_core mower_pnc_cpp mower_description mower_gazebo mower_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 运行 9 套 GoogleTest 核心算法与安全机单元测试
colcon test --packages-select mower_core --event-handlers console_direct+
colcon test-result --verbose
```

### 6.2 一键生成企业级量化基准评测报告

```bash
source install/setup.bash
ros2 run mower_pnc_cpp run_enterprise_benchmarks
```

### 6.3 启动 Gazebo Fortress 黄金庭院（10 m × 8 m）全栈闭环自主割草

```bash
source install/setup.bash
# 带 GUI 可视化启动（若在无头服务器运行可加 headless:=true）
ros2 launch mower_pnc_cpp golden_yard_mission.launch.py world:=golden_yard headless:=false

# 可选：在另一终端查看实时遥测 JSON（含覆盖率、MPC 耗时、EKF 标准差、刀盘联锁状态）
ros2 topic echo /mower/pnc_status

# 可选：在线注入 320 ms 慢回调阻塞故障，验证多线程 CallbackGroup 实时隔离 (deadline_missed = 0)
ros2 topic pub --once /mower/inject_slow_callback_ms std_msgs/msg/Int32 "{data: 320}"
```

---

## 7. 仓库目录结构

```text
Autonomous_Mower_Project/
├── .github/workflows/ros2_ci.yml      # GitHub Actions ROS 2 Humble 编译与单测 CI 流水线
├── images/                            # Gazebo Fortress 3D 实景截图、动态 GIF 与核心算法实验图表
├── videos/                            # 关键场景 MP4 短视频演示（3D 全局割草 / 近景跟踪 / 动态绕障与断刀联锁）
├── docs/
│   ├── benchmarks/ENTERPRISE_BENCHMARK_REPORT.md  # 自动生成的量化评测报告
│   ├── architecture.md                # 系统架构说明
│   └── parameters.md                  # 关键参数手册
└── src/
    ├── mower_core/                    # 纯 C++17 零 ROS 依赖规控/状态估计/安全机核心库 + 9 套 GTest 单测
    ├── mower_pnc_cpp/                 # ROS 2 Humble LifecycleNode 多线程实时节点与基准评测可执行程序
    ├── mower_description/             # Husqvarna 415X URDF/Xacro 模型与传感器外参定义
    ├── mower_gazebo/                  # Gazebo Fortress 仿真世界（golden_yard.sdf 10×8m / lawn_garden.sdf 24×20m）
    ├── mower_bringup/                 # 仿真桥接与 REP-105 TF 启动配置
    ├── mower_slam/                    # slam_toolbox 在线异步建图配置
    └── mower_exploration/             # 自主边界探索建图辅助功能包
```
