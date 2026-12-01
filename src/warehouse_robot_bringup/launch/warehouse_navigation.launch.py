from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    SetEnvironmentVariable
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    bringup_path = Path(
        get_package_share_directory(
            'warehouse_robot_bringup'
        )
    )

    nav2_path = Path(
        get_package_share_directory('nav2_bringup')
    )

    map_path = bringup_path / 'maps' / 'warehouse_map.yaml'
    params_path = bringup_path / 'config' / 'nav2.yaml'
    rviz_path = bringup_path / 'rviz' / 'warehouse_robot.rviz'

    # 1. 机器人仿真系统
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(bringup_path / 'launch' /
                'simulation.launch.py')
        )
    )

    # 2. AMCL + Nav2
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav2_path / 'launch' /
                'bringup_launch.py')
        ),
        launch_arguments={
            'map': str(map_path),
            'params_file': LaunchConfiguration('nav2_params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'slam': 'False',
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

    return LaunchDescription([

        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=str(params_path),
            description='Navigation configuration file'
        ),

        SetEnvironmentVariable(
            'ROS_DOMAIN_ID', '0'
        ),

        SetEnvironmentVariable(
            'ROS_LOCALHOST_ONLY', '1'
        ),

        simulation,

        TimerAction(
            period=10.0,
            actions=[navigation, rviz]
        )
    ])
