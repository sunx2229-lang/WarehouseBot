
from pathlib import Path

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    SetEnvironmentVariable,
    ExecuteProcess,
    RegisterEventHandler,
    LogInfo
)

from launch.event_handlers import OnProcessExit

from launch.substitutions import LaunchConfiguration

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    bringup = Path(
        get_package_share_directory(
            'warehouse_robot_bringup'
        )
    )

    nav2 = Path(
        get_package_share_directory('nav2_bringup')
    )

    params = LaunchConfiguration('nav2_params_file')

    map_path = bringup / 'maps' / 'warehouse_map.yaml'

    rviz_path = bringup / 'rviz' / 'warehouse_robot.rviz'

    # 1. 底层仿真系统
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(bringup / 'launch' /
                'simulation.launch.py')
        )
    )

    # 2. 地图服务器和 AMCL
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2 / 'launch' /
                'localization_launch.py')
        ),
        launch_arguments={
            'map': str(map_path),
            'params_file': params,
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False'
        }.items()
    )

    # 3. RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', str(rviz_path)],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # 4. 定位就绪检测
    readiness = ExecuteProcess(
        cmd=[
            'python3',
            str(bringup / 'launch' /
                'wait_for_localization.py'),
            '--ros-args',
            '-p',
            'use_sim_time:=true'
        ],
        output='screen'
    )

    # 5. Nav2 导航系统
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2 / 'launch' /
                'navigation_launch.py')
        ),
        launch_arguments={
            'params_file': params,
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False'
        }.items()
    )

    # 6. 定位检测成功后自动启动导航
    def on_localization_ready(event, context):

        if context.is_shutdown:
            return []

        if event.returncode != 0:

            return [
                LogInfo(
                    msg='Localization check failed.'
                )
            ]

        return [
            LogInfo(
                msg='Localization ready. Launching Nav2.'
            ),
            navigation
        ]

    return LaunchDescription([

        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=str(
                bringup / 'config' / 'nav2.yaml'
            ),
            description='Nav2 configuration file'
        ),

        SetEnvironmentVariable(
            'ROS_DOMAIN_ID', '0'
        ),

        SetEnvironmentVariable(
            'ROS_LOCALHOST_ONLY', '1'
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=readiness,
                on_exit=on_localization_ready
            )
        ),

        simulation,

        TimerAction(
            period=10.0,
            actions=[
                localization,
                rviz,
                readiness
            ]
        )
    ])
