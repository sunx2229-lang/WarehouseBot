# WarehouseBot

基于 ROS2 Humble 与 Gazebo 的自主仓储配送机器人系统。

![WarehouseBot Demo](docs/images/demo.png)

## 1. 项目简介

WarehouseBot 是一个面向室内仓储物流场景的移动机器人仿真项目，实现了从机器人建模、底盘控制、传感器融合、自主建图定位、路径规划到配送任务调度的完整机器人软件系统。

项目采用 C++17 开发核心控制与规划模块，通过 Nav2 插件机制集成自主实现的 Indexed-JPS 全局路径规划算法，并提供 Python 图形化配送控制面板。

## 2. 核心功能

- URDF 机器人建模与 Gazebo 物理仿真。
- C++ 差速底盘运动控制与速度指令超时保护。
- LiDAR 环境感知与障碍物检测。
- 轮式里程计、IMU 与 EKF 多传感器融合。
- SLAM Toolbox 建图与 AMCL 定位。
- 自研 Indexed-JPS 全局路径规划插件。
- 动态 Costmap 索引缓存与重建机制。
- DWB 局部规划与动态避障。
- 基于 FSM 的仓储配送任务管理。
- FIFO 多订单调度、任务取消、超时与异常恢复。
- Tkinter 可视化配送控制面板。
- 基于生命周期状态检测的全系统统一启动。

## 系统架构

![System Architecture](docs/images/system_architecture.svg)

## 3. 技术栈

| 类别 | 技术 |
|---|---|
| 开发语言 | C++17、Python |
| 操作系统 | Ubuntu 22.04 / WSL2 |
| 机器人中间件 | ROS2 Humble |
| 仿真平台 | Gazebo Fortress |
| 可视化 | RViz2、Tkinter |
| 建图定位 | SLAM Toolbox、AMCL |
| 状态估计 | robot_localization / EKF |
| 自主导航 | Nav2、Indexed-JPS、DWB |
| 构建工具 | CMake、ament_cmake、colcon |
| 版本管理 | Git |

## 4. 功能包说明

| 功能包 | 职责 |
|---|---|
| warehouse_robot_description | 机器人模型与传感器定义 |
| warehouse_robot_bringup | 仿真启动、地图和导航配置 |
| warehouse_robot_control | 底盘运动控制 |
| warehouse_robot_perception | 雷达感知与障碍物检测 |
| warehouse_robot_localization | 里程计与传感器融合 |
| warehouse_jps_planner | 自研 JPS 全局规划插件 |
| warehouse_robot_tasks | 任务调度、异常处理与控制面板 |

## 5. 路径规划优化

针对原始 JPS 在跳点搜索过程中存在的重复直线扫描问题，设计目标无关方向索引，将直线跳点查询转换为常数时间索引查询。

通过比较 Costmap 二值化结果，在地图保持不变时复用已有索引，在地图发生变化时重新构建索引，实现动态环境下的索引管理。

该方法保持原始 JPS 的搜索规则及最短路径代价一致性。

## Indexed-JPS 优化机制

![JPS Mechanism](docs/images/jps_mechanism.svg)

## 6. 实验结果

测试环境：Intel/AMD x86-64 笔记本平台、WSL2 Ubuntu 22.04、C++17、GCC -O3。

基于固定仓库 Costmap，采用随机种子 42 生成 100 组规划任务。

| 算法 | 中位搜索耗时 |
|---|---:|
| A* | 0.027613 ms |
| Original-JPS | 0.047017 ms |
| Indexed-JPS | 0.014482 ms |

- 100 组仓库地图规划任务正确性验证全部通过。
- 相比 A* 的配对中位搜索加速比为 2.063 倍。
- 相比 Original-JPS 的配对中位搜索加速比为 3.279 倍。
- 相比 A* 的扩展节点数量减少 99.02%。

## 算法性能

![Planner Performance](docs/images/planner_performance.svg)

上述数据为离线搜索性能，不包含索引构建、ROS2 通信和完整 Nav2 规划流程开销。

系统回归测试覆盖正常配送、FIFO 调度、错误订单拦截、任务取消、故障恢复与导航超时处理。

实验数据保存在 `reports/regression/`。

## 7. 编译与启动

在已安装 ROS2 Humble 和 Gazebo Fortress 的环境中，进入项目根目录。

```bash
source /opt/ros/humble/setup.bash

rosdep install --from-paths src --ignore-src -r -y

sudo apt install -y python3-tk python3-yaml

colcon build --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

启动完整系统：

```bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1

ros2 launch warehouse_robot_tasks warehouse_system.launch.py
```

在 RViz2 中使用 2D Pose Estimate 设置正确初始位姿。导航系统就绪后，配送任务管理器与图形控制面板自动启动。

## 8. 配送任务接口

| ROS2 接口 | 功能 |
|---|---|
| /delivery/task | 提交配送订单 |
| /delivery/state | 当前任务状态 |
| /delivery/queue_size | 等待订单数量 |
| /delivery/cancel | 取消当前任务 |
| /delivery/reset | 恢复任务调度 |
| /navigate_to_pose | Nav2 导航 Action |

通过图形界面选择取货和送货站点，提交订单后机器人自动完成配送任务。

也可以通过终端提交：

```bash
ros2 topic pub --once /delivery/task \
    std_msgs/msg/String \
    "{data: 'pickup_a dropoff_b'}"
```

## 9. 项目限制

当前项目基于 Gazebo 仿真环境，装卸货通过计时模拟。任务队列存储在内存中，尚未进行真实机器人硬件部署及工业安全认证。