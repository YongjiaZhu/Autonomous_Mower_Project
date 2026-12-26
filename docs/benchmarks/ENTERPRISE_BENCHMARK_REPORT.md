# 415X Autonomous Lawn Mower — Enterprise C++17 / ROS 2 Benchmark Report

## 1. Planning & Incremental Replanning Performance

| Task / Scenario | Baseline (Python) | C++17 `mower_core` | Speedup / Gain |
|---|---|---|---|
| Full Garden `A*` (24m x 20m @ 0.05m) | 15.882 ms | **3.039 ms** | **5.227x faster** |
| Golden Yard `A*` (10m x 8m @ 0.05m) | — | **0.356 ms** | Sub-millisecond |
| Sudden Gate Blockage Replan | Full `A*`: 0.142 ms (780 nodes) | **`D* Lite`: 0.384 ms** (748 vertices) | Incremental repair |
| Inter-Cell Transit Order (`golden_yard`) | Greedy: 35.454 m | **`2-opt` TSP: 29.029 m** | **-18.123% deadhead** |

## 2. Wet-Grass Slip (0.05 m/s) + Slope Yaw Pull + 50 ms Latency Controller Ablation

| Controller | Tracking RMSE (m) | Max Error (m) | Mean (ms) | P95 (ms) | P99 (ms) | WCET (ms) |
|---|---|---|---|---|---|---|
| Legacy Python `SciPy L-BFGS-B` MPC (Ideal) | 0.0055 (ideal) / aborted@1.8m/s | — | 3.294 – 11.710 | — | — | >15.0 |
| **C++17 PID (Anti-Windup)** | **0.039** | 0.091 | **0.000** | 0.000 | 0.000 | 0.007 |
| **C++17 Sparse QP-MPC (No DOB)** | **0.038** | 0.056 | **0.055** | 0.188 | 0.260 | 0.306 |
| **C++17 Sparse QP-MPC + DOB Crab-Angle** | **0.005** | 0.007 | **0.054** | 0.145 | 0.240 | 0.442 |

## 3. End-to-End Closed-Loop Coverage Audit (`golden_yard` 10m x 8m, Dirty-Sim + Tree RTK Outage)

| Metric | Legacy Python V4 (`result.json`) | Upgraded C++17 System |
|---|---|---|
| Mission Status | `aborted` (`scan_obstacle_0.40m` @ 22.6s) | **`completed` (0 collisions, 0 aborts)** |
| Planned Coverage | 97.60% | **99.524%** |
| **Actual Closed-Loop Mowed Coverage** | **0.73% – 10.70%** | **97.471%** |
| Driven Distance / Duration | 7.57 m (aborted) | **333.772 m / 9.610 min** |
