# 415X mower | C++17 software-in-the-loop experiments

Kinematic simulation on a static grid parsed from the SDF. No Gazebo physics, live sensors, ROS safety supervisor or physical mower. Timings are single-run measurements on the current host.

## 1. Planning

| Search | Time (ms) | Nodes / Vertices |
|---|---:|---:|
| A* full garden (24m x 20m @ 0.05m) | 3.138 | 15546 |
| A* golden yard (10m x 8m @ 0.05m) | 0.383 | 1742 |
| A* blocked gate | 0.148 | 780 |
| D* Lite blocked gate | 0.410 | 748 |

Both route variants use the same corner repair and turn buffer (0.120 m). The order score includes the +2.8 obstacle penalty. Blade-off transfers sum planned transit polylines.

| Metric | Greedy | 2-opt | Change |
|---|---:|---:|---:|
| Order score (penalized) | 35.454 | 29.029 | -18.123% |
| Blade-off transfers (m) | 47.736 | 30.278 | -36.573% |
| Route length (m) | 350.297 | 333.092 | -17.204 m |
| Planned coverage (%) | 96.983 | 96.922 | — |
| Unverified segments | 0 | 0 | — |

## 2. S-curve tracking

Lateral slip 0.05 m/s, yaw disturbance 0.03 rad/s, 50 ms command delay.

| Controller | RMSE (m) | Max err (m) | Mean (ms) | P95 (ms) | P99 (ms) | WCET (ms) |
|---|---:|---:|---:|---:|---:|---:|
| PID (Anti-Windup) | 0.039 | 0.091 | 0.000 | 0.000 | 0.000 | 0.008 |
| Sparse QP-MPC (No DOB) | 0.038 | 0.056 | 0.054 | 0.184 | 0.239 | 0.278 |
| Sparse QP-MPC + DOB | 0.005 | 0.007 | 0.053 | 0.147 | 0.239 | 0.284 |

## 3. Golden-yard closed-loop kinematic SIL sweep

Passed: **10/10** runs (zero-margin chassis overlap checked at each 0.05 s step and 5x interpolated sub-steps).

| Variant | Max v (m/s) | Slip (m/s) | Legs | Step overlaps | Sub-step overlaps | Coverage (%) | Driven (m) | Sim time (s) | Max EKF err (m) | Rej (wheel / RTK) | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Revised | 0.8500 | -0.0500 | 115/115 | 0 | 0 | 94.6405 | 325.7751 | 597.0500 | 0.1640 | 0 / 13 | Pass |
| Revised | 0.8500 | -0.0250 | 115/115 | 0 | 0 | 95.1172 | 324.1624 | 596.3500 | 0.1184 | 0 / 0 | Pass |
| Revised | 0.8500 | 0.0000 | 115/115 | 0 | 0 | 95.2773 | 322.9694 | 596.4000 | 0.0761 | 0 / 0 | Pass |
| Revised | 0.8500 | 0.0250 | 115/115 | 0 | 0 | 95.2240 | 324.0230 | 596.2500 | 0.0536 | 0 / 0 | Pass |
| Revised | 0.8500 | 0.0500 | 115/115 | 0 | 0 | 95.0058 | 325.3198 | 596.6000 | 0.0970 | 0 / 0 | Pass |
| Revised | 0.9000 | -0.0500 | 115/115 | 0 | 0 | 94.5847 | 325.7409 | 575.8000 | 0.1670 | 0 / 14 | Pass |
| Revised | 0.9000 | -0.0250 | 115/115 | 0 | 0 | 95.0484 | 324.1714 | 575.4000 | 0.1190 | 0 / 0 | Pass |
| Revised | 0.9000 | 0.0000 | 115/115 | 0 | 0 | 95.2335 | 322.9348 | 575.2500 | 0.0794 | 0 / 0 | Pass |
| Revised | 0.9000 | 0.0250 | 115/115 | 0 | 0 | 95.2062 | 323.9196 | 575.1000 | 0.0551 | 0 / 0 | Pass |
| Revised | 0.9000 | 0.0500 | 115/115 | 0 | 0 | 94.8611 | 325.3193 | 575.3500 | 0.0955 | 0 / 0 | Pass |
