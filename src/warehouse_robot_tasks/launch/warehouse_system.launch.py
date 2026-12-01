
from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    RegisterEventHandler,
    LogInfo
)

from launch.conditions import IfCondition

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    bringup_share = Path(
        get_package_share_directory(
            "warehouse_robot_bringup"
        )
    )

    tasks_share = Path(
        get_package_share_directory(
            "warehouse_robot_tasks"
        )
    )

    # 可选参数：是否启动控制面板
    dashboard_arg = DeclareLaunchArgument(
        "dashboard",
        default_value="true"
    )

    # 复用已经完成的导航系统
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                bringup_share
                / "launch"
                / "warehouse_navigation.launch.py"
            )
        ),
        launch_arguments={
            "nav2_params_file": str(
                bringup_share
                / "config"
                / "nav2_jps_indexed.yaml"
            )
        }.items()
    )

    # 导航就绪检测
    readiness = ExecuteProcess(
        cmd=[
            "/usr/bin/python3",
            "-u",
            str(
                tasks_share
                / "scripts"
                / "wait_for_navigation.py"
            )
        ],
        output="screen"
    )

    # C++ 配送管理器
    manager = Node(
        package="warehouse_robot_tasks",
        executable="delivery_manager",
        output="screen",
        parameters=[
            str(
                tasks_share
                / "config"
                / "manager.yaml"
            )
        ]
    )

    # Python 可视化控制面板
    dashboard = ExecuteProcess(
        cmd=[
            "/usr/bin/python3",
            "-u",
            str(
                tasks_share
                / "scripts"
                / "delivery_dashboard.py"
            )
        ],
        condition=IfCondition(
            LaunchConfiguration("dashboard")
        ),
        output="screen"
    )

    # 导航检测程序退出后的处理
    def on_navigation_ready(event, context):

        if context.is_shutdown:
            return []

        if event.returncode != 0:

            return [
                LogInfo(
                    msg=(
                        "Navigation not ready. "
                        "Delivery system will not start."
                    )
                )
            ]

        return [
            LogInfo(
                msg="NAV2 READY: Starting delivery system"
            ),

            manager,

            dashboard
        ]

    ready_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=readiness,
            on_exit=on_navigation_ready
        )
    )

    return LaunchDescription([
        dashboard_arg,
        ready_handler,
        navigation,
        readiness
    ])
