cmake_minimum_required(VERSION 3.8)

project(warehouse_robot_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(diff_drive_node
    src/diff_drive_node.cpp
)

ament_target_dependencies(diff_drive_node
    rclcpp
    geometry_msgs
    std_msgs
)
# 键盘遥控节点
add_executable(keyboard_teleop_node
    src/keyboard_teleop_node.cpp
)

ament_target_dependencies(keyboard_teleop_node
    rclcpp
    geometry_msgs
)
install(TARGETS 
  diff_drive_node
  keyboard_teleop_node
  DESTINATION lib/${PROJECT_NAME}
)

# 自主避障节点
add_executable(obstacle_avoidance_node
    src/obstacle_avoidance_node.cpp
)

ament_target_dependencies(obstacle_avoidance_node
    rclcpp
    geometry_msgs
    std_msgs
)

install(TARGETS obstacle_avoidance_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()