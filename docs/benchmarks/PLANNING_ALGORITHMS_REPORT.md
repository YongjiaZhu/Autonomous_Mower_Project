# C++17 Full-Stack Path Planning & Trajectory Optimization Benchmark Report

## 1. Six C++17 Global Planners Across 5 Synthetic Scenarios + Real SLAM Toolbox Map

| Scenario | Planner | OK | Expanded | Length (m) | Turn Sum (°) | Max κ (1/m) | Reversals | Time (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Open Field (14x10m) | **Dijkstra** | YES | 11858 | 14.051 | 90.000 | 8.944 | 0 | **0.957** |
| Open Field (14x10m) | **A*** | YES | 265 | 14.051 | 810.000 | 8.944 | 0 | **0.040** |
| Open Field (14x10m) | **Theta*** | YES | 690 | 13.198 | 31.428 | 0.091 | 0 | **1.407** |
| Open Field (14x10m) | **JPS** | YES | 16 | 14.063 | 50.154 | 0.202 | 0 | **0.129** |
| Open Field (14x10m) | **RRT*** | YES | 2878 | 13.203 | 18.057 | 0.047 | 0 | **16.248** |
| Open Field (14x10m) | **Hybrid A*** | YES | 1131 | 13.440 | 99.088 | 1.165 | 0 | **1.541** |
| U-Shape Dead-End Trap | **Dijkstra** | YES | 7769 | 9.957 | 180.000 | 8.944 | 0 | **0.669** |
| U-Shape Dead-End Trap | **A*** | YES | 1907 | 10.003 | 206.565 | 6.325 | 0 | **0.254** |
| U-Shape Dead-End Trap | **Theta*** | YES | 2322 | 9.890 | 99.895 | 0.296 | 0 | **3.868** |
| U-Shape Dead-End Trap | **JPS** | YES | 11 | 10.086 | 206.565 | 1.562 | 0 | **0.070** |
| U-Shape Dead-End Trap | **RRT*** | YES | 2630 | 9.815 | 102.050 | 0.329 | 0 | **14.660** |
| U-Shape Dead-End Trap | **Hybrid A*** | YES | 1606 | 10.500 | 268.953 | 1.165 | 0 | **2.059** |
| Multi-Gate Maze | **Dijkstra** | YES | 7956 | 22.211 | 603.435 | 6.325 | 0 | **0.591** |
| Multi-Gate Maze | **A*** | YES | 6069 | 22.211 | 1683.435 | 6.325 | 0 | **0.775** |
| Multi-Gate Maze | **Theta*** | YES | 5812 | 20.854 | 387.252 | 2.491 | 0 | **12.928** |
| Multi-Gate Maze | **JPS** | YES | 15 | 22.203 | 584.119 | 2.000 | 0 | **0.075** |
| Multi-Gate Maze | **RRT*** | YES | 2347 | 21.322 | 399.178 | 1.841 | 0 | **13.300** |
| Multi-Gate Maze | **Hybrid A*** | YES | 8606 | 23.100 | 707.771 | 1.165 | 0 | **8.071** |
| Dense Obstacle Forest | **Dijkstra** | YES | 7836 | 12.607 | 476.565 | 8.944 | 0 | **0.652** |
| Dense Obstacle Forest | **A*** | YES | 1176 | 12.566 | 746.565 | 8.944 | 0 | **0.179** |
| Dense Obstacle Forest | **Theta*** | YES | 949 | 11.642 | 31.076 | 0.229 | 0 | **1.710** |
| Dense Obstacle Forest | **JPS** | YES | 37 | 12.502 | 488.660 | 2.000 | 0 | **0.061** |
| Dense Obstacle Forest | **RRT*** | YES | 2475 | 11.627 | 33.120 | 0.247 | 0 | **13.501** |
| Dense Obstacle Forest | **Hybrid A*** | YES | 1288 | 12.180 | 155.710 | 1.165 | 0 | **2.334** |
| Reverse Dock Bay (SE2) | **Dijkstra** | YES | 5182 | 7.420 | 180.000 | 6.325 | 0 | **0.394** |
| Reverse Dock Bay (SE2) | **A*** | YES | 423 | 7.433 | 566.565 | 6.325 | 0 | **0.054** |
| Reverse Dock Bay (SE2) | **Theta*** | YES | 135 | 6.868 | 0.000 | 0.000 | 0 | **0.461** |
| Reverse Dock Bay (SE2) | **JPS** | YES | 7 | 7.367 | 134.119 | 0.775 | 0 | **0.045** |
| Reverse Dock Bay (SE2) | **RRT*** | YES | 2643 | 6.868 | 0.000 | 0.000 | 0 | **15.046** |
| Reverse Dock Bay (SE2) | **Hybrid A*** | YES | 5465 | 10.920 | 169.865 | 1.165 | 0 | **4.819** |
| Real SLAM Toolbox Map | **Dijkstra** | YES | 34326 | 12.071 | 585.000 | 12.649 | 0 | **3.561** |
| Real SLAM Toolbox Map | **A*** | YES | 7998 | 12.071 | 2655.000 | 12.649 | 0 | **1.353** |
| Real SLAM Toolbox Map | **Theta*** | YES | 912 | 11.180 | 0.000 | 0.000 | 0 | **8.771** |
| Real SLAM Toolbox Map | **JPS** | YES | 38 | 12.071 | 225.000 | 8.944 | 0 | **0.607** |
| Real SLAM Toolbox Map | **RRT*** | YES | 862 | 11.180 | 0.000 | 0.000 | 0 | **3.011** |
| Real SLAM Toolbox Map | **Hybrid A*** | YES | 27 | 10.920 | 0.000 | 0.000 | 0 | **4.607** |

## 2. Backend Sparse ADMM QP Corridor Smoothing + Curvature-Limited Speed Profiling

| Scenario | Length Raw → QP (m) | Max κ Raw → QP (1/m) | ∫κ²ds Raw → QP | Smooth Gain | QP Solve (ms) | Total Time (s) | Collision-Free |
|---|---|---|---|---:|---:|---:|---:|
| Multi-Gate Maze | 21.845 → 21.445 | 5.541 → **4.738** | 61.548 → **19.245** | **-68.732%** | 0.430 | 30.434 | YES |
| Golden Yard (10×8m) | 6.624 → 6.557 | 2.765 → **0.159** | 4.599 → **0.031** | **-99.324%** | 0.049 | 9.350 | YES |

## 3. Frenet Quintic Lattice + CV Dynamic Prediction + ST-Graph DP Speed Planning

| Metric | Value |
|---|---|
| Decision Mode | **`YIELD_FOLLOW`** |
| Selected Lateral Offset `d*` | `0.840 m` |
| Min Static ESDF Clearance | `0.400 m` |
| Dynamic Crossing Min TTC | `1.500 s` |
| Recommended Initial Speed | `0.600 m/s` |
| Total Compute Time (Lattice + ST DP) | **`0.051 ms`** |

## 4. Replanning Boundary Analysis (`D* Lite` Incremental Repair vs Full `A*`)

| Planner | Replan Time (ms) | Nodes / Vertices Touched | Engineering Takeaway |
|---|---:|---:|---|
| Full `A*` | `0.150` | `780` | Fast on tiny 10×8m maps with zero heap persistence overhead |
| **`D* Lite`** | **`0.552`** | `1036` | Local vertex repair avoids re-expanding unaffected global regions on large dynamic maps |
