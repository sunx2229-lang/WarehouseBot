cmake_minimum_required(VERSION 3.8)

project(warehouse_robot_bringup)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        launch
        worlds
        config
        maps
        rviz
        models
    DESTINATION share/${PROJECT_NAME}
)

ament_package()