# 基于现代 C++17 与 ROS2 Humble 的无人系统全栈路径规划、轨迹优化与鲁棒控制系统（415X 验证平台）

[![ROS 2 Humble C++17 CI](https://github.com/YongjiaZhu/Autonomous_Mower_Project/actions/workflows/ros2_ci.yml/badge.svg)](https://github.com/YongjiaZhu/Autonomous_Mower_Project/actions/workflows/ros2_ci.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)
![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-22314E.svg)
![GTest](https://img.shields.io/badge/GTest-20%2F20%20Passing-brightgreen.svg)
![ASan/UBSan](https://img.shields.io/badge/ASan%2FUBSan-0%20Leaks%20%7C%200%20UB-success.svg)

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
      <b>动态演示 1：Gazebo Fortress 3D 完整半庭院闭环自主割草（42 段沿边+牛耕条带，南半庭院实割 94.4%）</b>
    </td>
    <td align="center" width="50%">
      <img src="images/demo_avoid_and_rtk.gif" width="420"><br>
      <b>动态演示 2：窄门突发障碍 D* Lite/DWA 绕行 + 瞬时断刀 + 树冠 RTK 失锁</b>
    </td>
  </tr>
</table>

高清 MP4 完整演示视频（存放在 [`videos/`](videos/) 目录）：

- ▶️ [点击查看演示视频 1：Gazebo Fortress 3D 完整半庭院自主割草闭环 · 42 段条带实割 94.4%（MP4）](videos/01_gazebo_3d_golden_yard_mowing.mp4)
- ▶️ [点击查看演示视频 2：415X 割草机近景轨迹跟踪与转弯姿态控制（MP4）](videos/02_gazebo_3d_closeup_tracking.mp4)
- ▶️ [点击查看演示视频 3：突发障碍 D* Lite / DWA 绕行、单周期安全断刀与树冠 RTK 失锁 EKF 融合（MP4）](videos/03_key_highlights_avoid_and_rtk.mp4)
- ▶️ [点击查看演示视频 4：**Gazebo Fortress 3D 独立侧向横穿动态障碍最小绕行避障（基于真实 /scan 4D-KF 追踪 · 额外绕行仅 +4.1%）+ 平滑回归原路线 + 刀盘联锁停转（MP4）**](videos/04_gazebo_dynamic_avoid_slope_blade.mp4)

<p align="center">
  <img src="images/demo_gazebo_dynamic_avoid.gif" width="680"><br>
  <b>动态演示 3：Gazebo Fortress 3D 独立侧向横穿动态避障 —— 正常直行中侧方障碍垂直冲出（+Y 绝不跟随）→ C++17 Frenet 最小绕行平滑转弯（最大横偏 0.50 m / 真实 /scan 4D-KF 追踪 · 额外绕行 +4.1%）+ 刀盘安全停转（38→0 rad/s）→ 平滑回归原规划路线（终点偏差 0.01 m）</b>
</p>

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

---

### 4.5 前端 C++17 六大全局规划器统一框架横评（含零 SDF 真实 `slam_toolbox` 地图）

为摆脱单一启发式或理想仿真真值依赖，在 `src/mower_core` 中抽象统一接口 `IGlobalPlanner`，将 **`Dijkstra`、`A*`、`Theta*`（Any-Angle 视线优化）、`JPS`（Jump Point Search，无穿角强制邻居修剪）、`RRT*` 与非完整运动学 `Hybrid A*`（SE(2) 倒车原语 + `610×450 mm` 有向矩形足迹校验）** 全部以纯 C++17 实现，并在 5 类极端场景 + 真实 `slam_toolbox` 实扫地图（`maps/planning_reference/garden_both_latest.yaml`，`659×852`）上实现 **36 / 36（100%）** 规划成功：

<p align="center">
  <img src="images/08_six_planners_cpp_benchmark.png" width="880">
</p>

<p align="center">
  <b>图 7  C++17 六大全局规划器统一框架横评：开阔场 / U 型死胡同 / 多窄门迷宫 / 密集障碍林 / SE(2) 倒车入库 / 真实 SLAM 建图地图（零 SDF 上帝视角）</b>
</p>

| 代表性场景 | `Dijkstra` | `A*` | `JPS`（跳点剪枝） | `Theta*`（任意角） | `RRT*` | `Hybrid A*`（SE(2) 运动学） |
|---|---:|---:|---:|---:|---:|---:|
| **多窄门迷宫**（节点 / 耗时） | `7956` / `0.567 ms` | `6069` / `0.742 ms` | **`15` / `0.061 ms`（-99.8% 节点）** | `5812` / `12.850 ms`（最短 `20.85 m`） | `2347` / `12.658 ms` | `8606` / `7.564 ms`（**`κ_max=1.165`**） |
| **U 型死胡同**（节点 / 耗时） | `7769` / `0.612 ms` | `1907` / `0.234 ms` | **`11` / `0.064 ms`（快 3.7×）** | `2322` / `3.914 ms`（`κ_max=0.296`） | `2630` / `14.424 ms` | `1606` / `1.945 ms`（**`κ_max=1.165`**） |
| **真实 SLAM 地图**（`659×852`） | `34326` / `3.486 ms` | `7998` / `1.336 ms` | **`38` / `0.599 ms`（少 210× 节点）** | `912` / `8.578 ms`（最短 `11.18 m`） | `862` / `2.922 ms` | **`27` / `4.800 ms`**（`10.92 m`） |
| **倒车入库 S5（`yaw=180°`）** | 忽略朝向穿墙侧停 | 忽略朝向侧停 | 忽略朝向侧停 | 忽略朝向侧停 | 忽略朝向侧停 | **唯一满足终点朝向与矩形包络（`4.967 ms`）** |

> 完整 36 组指标报告由 `ros2 run mower_pnc_cpp run_planning_suite_benchmarks` 一键复现：[`docs/benchmarks/PLANNING_ALGORITHMS_REPORT.md`](docs/benchmarks/PLANNING_ALGORITHMS_REPORT.md)。

---

### 4.6 后端连续轨迹优化：安全走廊稀疏 ADMM `QP` 平滑 + 曲率限速速度规划（`Path → Trajectory`）

直接复用自研 `SparseAdmmQpSolver`，在 `ESDF` 推导的安全凸盒走廊（Safe Corridor Box）硬约束下联合优化 **二阶平滑项（Apollo `FEM_POS_DEVIATION`）+ 长度项 + 参考贴合项**，并通过 **曲率侧向加速度限速 $v \le \sqrt{a_{	ext{lat,max}}/|\kappa|}$ + 前后向加减速扫描 + 时间积分** 输出工业标准 `TrajectoryPoint {x, y, s, yaw, kappa, v, a, t}`：

<p align="center">
  <img src="images/09_qp_corridor_smooth_and_speed.png" width="880">
</p>

<p align="center">
  <b>图 8  多窄门迷宫后端稀疏 ADMM QP 安全走廊平滑路径与速度热力图（左）、曲率抑制（右上）与前瞻速度/加速度曲线（右下）</b>
</p>

| 场景 | 路径长度 Raw → QP (m) | 峰值曲率 $\kappa_{\max}$ Raw → QP | 曲率平方积分 $\int\kappa^2 ds$ | 平滑收益 | QP 求解耗时 | 无碰撞验证 |
|---|---|---|---|---:|---:|---:|
| **多窄门迷宫** | `21.845 → 21.445` | `5.541 → 4.738 1/m` | `61.548 → 19.245` | **`-68.73%`** | **`0.449 ms`** | **YES** |
| **黄金庭院（`10×8 m`）** | `6.624 → 6.557` | `2.765 → 0.159 1/m` | `4.599 → 0.031` | **`-99.32%`** | **`0.058 ms`** | **YES** |

---

### 4.7 动态障碍时空避障：`Frenet` 五次多项式横移采样 + CV 预测 + `ST` 图 DP 速度规划

面向横穿行人 / 移动障碍物场景（`src/mower_core/src/frenet_st_planner.cpp`），构建参考线 Frenet 坐标系，并行采样五次多项式横向候选轨迹绕开静止障碍，并对动态障碍进行恒速（CV）预测投影至 **`ST`（路程—时间）图**，通过 **动态规划（DP）** 求解最优速度曲线与语义决策（`CRUISE / OVERTAKE_BYPASS / YIELD_FOLLOW / STOP_WAIT`）：

<p align="center">
  <img src="images/10_frenet_st_dynamic_avoid.png" width="880">
</p>

<p align="center">
  <b>图 9  Frenet 五次多项式候选轨迹簇（左，红色虚线为碰撞剔除候选，绿色为最优 `d* = +0.84 m` 绕行路径）与 ST 图动态规划让行速度曲线（右）</b>
</p>

- **决策结果**：`YIELD_FOLLOW`（识别到横穿行人 `TTC = 1.50 s`，提前降速至 `0.40 m/s` 安全滞后避让后加速恢复巡航）；
- **单周期总耗时（Lattice 采样 + CV 预测 + ST-DP）**：**`0.054 ms`**（54 微秒）。

---

### 4.8 重规划边界诚实剖析：`D* Lite` 增量修复 vs 全量 `A*`

在 `10 m × 8 m` 小地图局部封门测试中，实测 **`A*` 全量重算 `0.153 ms`（780 节点）** 快于 **`D* Lite` 增量修复 `0.559 ms`（1036 顶点）**——原因在于小规模栅格下 `D* Lite` 的双键值优先队列维护与节点重入堆开销超过了局部省下的搜索量；而在大尺度持续动态更新场景中，增量修复可避免反复扩展未受影响的全局区域。因此在工程上采用 **“小图 / 大面积变化切回 `A*/JPS`，大图局部变化用 `D* Lite`”** 的混合切换策略。

---

### 4.9 准量产系统栈集成：SLAM/AMCL 定位接管、Nav2 标准插件、`BehaviorTree.CPP`、时间同步与物理动态场景

为全面对齐主流大厂量产移动机器人与无人系统架构，仓库已补齐以下 **6 项标准工程组件**（全部在 ROS 2 Humble 下零警告编译通过，[`src/mower_nav2_plugins`](src/mower_nav2_plugins)、[`src/mower_slam`](src/mower_slam)、[`src/mower_pnc_cpp`](src/mower_pnc_cpp)）：

| 工程组件 | 实现路径与关键机制 | 验证状态 |
|---|---|---|
| **在线 `slam_toolbox` 定位 / `AMCL` + 树冠 RTK 失锁接管** | `src/mower_slam/config/mapper_params_localization.yaml`、`amcl_params.yaml`、`localization.launch.py`；`MowerPncLifecycleNode` 订阅 `/pose` 与 `/amcl_pose`，树冠 RTK 遮挡或 `ekf_pos_std > 0.16 m` 时自动切入激光定位融合防漂移 | **编译 + 单测通过**（`LocalizationHandoverTest`） |
| **标准 `Nav2` 插件封装（`pluginlib`）** | 新建包 **`mower_nav2_plugins`**，封装 `JpsQpGlobalPlanner`（`nav2_core::GlobalPlanner`）与 `OsqpMpcDobController`（`nav2_core::Controller`），配套 `nav2_mower_params.yaml` | **编译 + `pluginlib` 导出验证通过** |
| **`BehaviorTree.CPP v3` 任务编排** | `src/mower_pnc_cpp/config/mower_mission_bt.xml` 定义 `Fallback` 优先级决策树（`EmergencyStop → LowBatteryDock → ObstacleAvoidBladeOff → ExecuteCoverageMow`），在实时控制周期 tick | **编译 + 节点加载就绪** |
| **`message_filters` 时间同步 + $\omega \times r$ 杆臂补偿** | `ApproximateTime<Odometry, Imu>` 同步里程计与 IMU；`compensateLeverArmVelocity()` 精确消除传感器偏心旋转速度偏差 $\mathbf{v}_{\text{base}} = \mathbf{v}_{\text{meas}} - \boldsymbol{\omega}\times\mathbf{r}$ | **编译 + 单测通过**（`LeverArmCompensationTest`） |
| **Gazebo 真实物理动态场景与可控刀盘** | `mower_415x.urdf.xacro` 新增连续旋转关节 `blade_disk_joint`（`/mower/blade_cmd_vel`）；`golden_yard.sdf` 新增 `mu=0.22` 湿草区、`5.5°` 物理斜坡及 `TrajectoryFollower` 巡逻移动障碍宠物箱 | **实测 120 帧 3D 视频 / 337 odom / 180 scan** |
| **`rosbag2` 故障回放工具链** | `scripts/record_and_replay_rosbag_faults.sh` 支持一键录制与 `--clock` 确定性回放 `/clock /odom /imu /scan /cmd_vel /mower/blade_cmd_vel /pose /amcl_pose` | **脚本就绪**（`.db3` 默认由 `.gitignore` 过滤） |

<p align="center">
  <img src="images/11_gazebo_dynamic_scene_and_slope.png" width="760"><br>
  <b>图 10  升级后的 Gazebo Fortress 黄金庭院 3D 场景：415X 旋转刀盘机器人、巡逻动态障碍宠物箱、中央绿篱窄门、石砌花坛与 5.5° 物理草坡</b>
</p>

---

## 5. 软件工程质量保障与实时性故障注入压测

- **单元测试与内存安全消毒**：`mower_core` 配备 **20 套 `GoogleTest` 单元测试**（覆盖 `GridMap/EDT`、`A*`、`D* Lite`、`DWA`、`BCD + 2-opt`、稀疏 `QP Solver`、`QP-MPC + DOB`、`2D EKF`、`SafetySupervisor`），全量通过 `colcon test` 以及 **`AddressSanitizer + UndefinedBehaviorSanitizer`（`-fsanitize=address,undefined`）零内存泄漏、零越界校验**。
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
ros2 run mower_pnc_cpp run_planning_suite_benchmarks
```

### 6.3 启动 Gazebo Fortress 黄金庭院（10 m × 8 m）全栈闭环自主割草

```bash
source install/setup.bash
# 带 GUI 可视化启动（若在无头服务器运行可加 headless:=true）
ros2 launch mower_pnc_cpp golden_yard_mission.launch.py world:=golden_yard headless:=false

# 零 SDF 真值模式：直接加载 slam_toolbox 实扫的 .yaml/.pgm 占据栅格地图
ros2 launch mower_pnc_cpp golden_yard_mission.launch.py map_yaml:=$PWD/maps/planning_reference/garden_both_latest.yaml headless:=true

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
    ├── mower_core/                    # 纯 C++17 零 ROS 依赖规控/状态估计/安全机核心库 + 20 套 GTest 单测
    ├── mower_pnc_cpp/                 # ROS 2 Humble LifecycleNode 多线程实时节点与基准评测可执行程序
    ├── mower_description/             # Husqvarna 415X URDF/Xacro 模型与传感器外参定义
    ├── mower_gazebo/                  # Gazebo Fortress 仿真世界（golden_yard.sdf 10×8m / lawn_garden.sdf 24×20m）
    ├── mower_bringup/                 # 仿真桥接与 REP-105 TF 启动配置
    ├── mower_slam/                    # slam_toolbox 在线异步建图配置
    └── mower_exploration/             # 自主边界探索建图辅助功能包
```
