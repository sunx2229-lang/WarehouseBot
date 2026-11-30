
from pathlib import Path
import yaml

root = Path(__file__).resolve().parent.parent
path = root / "config" / "nav2.yaml"

config = yaml.safe_load(path.read_text())

# 1. 行为树导航器
bt = config["bt_navigator"]["ros__parameters"]

bt.update({
    "global_frame": "map",
    "robot_base_frame": "base_footprint",
    "odom_topic": "/odom",
    "use_sim_time": True
})

# 2. 全局路径规划器
planner = config["planner_server"]["ros__parameters"]

planner["expected_planner_frequency"] = 5.0

planner["GridBased"].update({
    "tolerance": 0.15,
    "use_astar": True,
    "allow_unknown": False
})

# 3. 局部控制器
controller = config["controller_server"]["ros__parameters"]

controller["controller_frequency"] = 20.0
controller["odom_topic"] = "/odom"

controller["progress_checker"].update({
    "required_movement_radius": 0.15,
    "movement_time_allowance": 15.0
})

controller["general_goal_checker"].update({
    "xy_goal_tolerance": 0.15,
    "yaw_goal_tolerance": 0.15
})

controller["FollowPath"].update({
    "min_vel_x": 0.0,
    "max_vel_x": 0.25,
    "min_vel_y": 0.0,
    "max_vel_y": 0.0,
    "max_vel_theta": 0.5,

    "min_speed_xy": 0.0,
    "max_speed_xy": 0.25,
    "min_speed_theta": 0.0,

    "acc_lim_x": 0.5,
    "acc_lim_theta": 1.0,
    "decel_lim_x": -0.5,
    "decel_lim_theta": -1.0,

    "vx_samples": 20,
    "vy_samples": 1,
    "vtheta_samples": 20,
    "sim_time": 2.0,

    "xy_goal_tolerance": 0.15,
    "trans_stopped_velocity": 0.05,
    "debug_trajectory_details": False
})

# 4. 全局代价地图
global_map = config["global_costmap"][
    "global_costmap"]["ros__parameters"]

global_map.update({
    "global_frame": "map",
    "robot_base_frame": "base_footprint",
    "robot_radius": 0.33,
    "resolution": 0.05,
    "track_unknown_space": True
})

global_map["inflation_layer"].update({
    "inflation_radius": 0.50,
    "cost_scaling_factor": 3.0
})

# 5. 局部代价地图
local_map = config["local_costmap"][
    "local_costmap"]["ros__parameters"]

local_map.update({
    "global_frame": "odom",
    "robot_base_frame": "base_footprint",
    "robot_radius": 0.33,
    "rolling_window": True,
    "width": 4,
    "height": 4,
    "resolution": 0.05,
    "update_frequency": 5.0,
    "publish_frequency": 2.0
})

local_map["inflation_layer"].update({
    "inflation_radius": 0.50,
    "cost_scaling_factor": 3.0
})

# 6. 恢复行为
behavior = config["behavior_server"]["ros__parameters"]

behavior.update({
    "robot_base_frame": "base_footprint",
    "max_rotational_vel": 0.5,
    "min_rotational_vel": 0.15,
    "rotational_acc_lim": 1.0
})

# 7. 速度平滑器
smoother = config["velocity_smoother"]["ros__parameters"]

smoother.update({
    "smoothing_frequency": 20.0,
    "feedback": "OPEN_LOOP",
    "odom_topic": "/odom",

    "max_velocity": [0.25, 0.0, 0.5],
    "min_velocity": [-0.15, 0.0, -0.5],

    "max_accel": [0.5, 0.0, 1.0],
    "max_decel": [-0.5, 0.0, -1.0]
})

# 保存参数
path.write_text(
    yaml.safe_dump(config, sort_keys=False),
    encoding="utf-8"
)

print("Nav2 configuration completed.")
print("Planner: NavFn A*")
print("Controller: DWB")
print("Robot radius: 0.33 m")
print("Maximum linear velocity: 0.25 m/s")
print("Maximum angular velocity: 0.5 rad/s")
