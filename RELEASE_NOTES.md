# WarehouseBot v2.0.0

**Release Date: 2026-12-02**

WarehouseBot is an autonomous warehouse delivery robot simulation system built with ROS 2 Humble, C++17, Gazebo Fortress and Nav2.

## Core Features

- Differential-drive robot modeling and motion control.
- LiDAR, IMU and wheel odometry integration.
- EKF sensor fusion, SLAM mapping and AMCL localization.
- Custom Indexed-JPS global planner plugin.
- Goal-independent directional indexing and dynamic costmap caching.
- FSM-based delivery management and FIFO task scheduling.
- Task cancellation, navigation timeout and failure recovery.
- Graphical delivery dashboard.
- Unified system launch with navigation readiness detection.
- Automated regression tests and performance reports.

## Benchmark Results

| Metric | Result |
|---|---:|
| Planning correctness | 100/100 |
| A* median search time | 0.027613 ms |
| Original-JPS median search time | 0.047017 ms |
| Indexed-JPS median search time | 0.014482 ms |
| Paired median speedup vs A* | 2.063x |
| Paired median speedup vs JPS | 3.279x |
| Expanded node reduction vs A* | 99.02% |
| Cancel confirmation time | 0.126 s |

Search benchmarks exclude index construction and ROS 2 integration overhead.

## Regression Tests

- Standard delivery: PASS
- FIFO scheduling: PASS
- Invalid task rejection: PASS
- Task cancellation and stop: PASS
- Queue recovery: PASS
- Navigation timeout: PASS

## Limitations

The current release is validated in simulation. Loading and unloading are simulated, the task queue is stored in memory, and real-world hardware deployment has not been performed.