
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    SetEnvironmentVariable,
    TimerAction
)

from launch_ros.actions import Node


def generate_launch_description():

    description_path = Path(
        get_package_share_directory('warehouse_robot_description')
    )

    bringup_path = Path(
        get_package_share_directory('warehouse_robot_bringup')
    )

    urdf_path = description_path / 'urdf' / 'warehouse_robot.urdf'
    world_path = bringup_path / 'worlds' / 'warehouse.sdf'

    # 1. Gazebo Server：CPU + OGRE2
    gazebo_server = ExecuteProcess(
        cmd=[
            'env',
            '-u', 'GALLIUM_DRIVER',
            '-u', 'MESA_D3D12_DEFAULT_ADAPTER_NAME',
            'LIBGL_ALWAYS_SOFTWARE=1',
            'ign', 'gazebo',
            '--force-version', '6',
            '-r', '-s',
            str(world_path),
            '--render-engine-server', 'ogre2',
        ],
        output='screen'
    )

    # 2. Gazebo GUI：NVIDIA + OGRE1
    gazebo_gui = ExecuteProcess(
        cmd=[
            'env',
            '-u', 'LIBGL_ALWAYS_SOFTWARE',
            'GALLIUM_DRIVER=d3d12',
            'MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA',
            'ign', 'gazebo',
            '--force-version', '6',
            '-g',
            '--render-engine-gui', 'ogre',
        ],
        output='screen'
    )

    # 3. 加载机器人
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'empty',
            '-name', 'warehouse_robot',
            '-file', str(urdf_path),
            '-z', '0.02',
        ],
        output='screen'
    )

    # 4. ROS2 与 Gazebo 通信桥
    bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=[
        '/warehouse_robot/left_wheel/cmd_vel@std_msgs/msg/Float64]ignition.msgs.Double',
        '/warehouse_robot/right_wheel/cmd_vel@std_msgs/msg/Float64]ignition.msgs.Double',
        '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
        '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
        '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
    ],
    output='screen'
    )

    # 5. 底盘控制
    controller = Node(
        package='warehouse_robot_control',
        executable='diff_drive_node',
        output='screen'
    )

    # 6. 激光雷达感知
    perception = Node(
        package='warehouse_robot_perception',
        executable='laser_perception_node',
        output='screen'
    )

    # 7. 轮式里程计
    odometry = Node(
        package='warehouse_robot_localization',
        executable='wheel_odometry_node',
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    # 8. 机器人状态发布
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': urdf_path.read_text(),
            'use_sim_time': True
        }],
        output='screen'
    )

    # 9. 雷达静态坐标变换
    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='laser_static_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.025',
            '--frame-id', 'laser_link',
            '--child-frame-id',
            'warehouse_robot/base_footprint/lidar',
        ],
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    # IMU 静态坐标变换
    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id',
            'warehouse_robot/base_footprint/imu_sensor',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # IMU 数据处理
    imu_filter = Node(
        package='warehouse_robot_localization',
        executable='imu_filter_node',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # EKF 传感器融合
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[
            str(bringup_path / 'config' / 'ekf.yaml')
        ],
        remappings=[
            ('odometry/filtered', '/odom')
        ],
        output='screen'
    )

    return LaunchDescription([

        SetEnvironmentVariable('ROS_DOMAIN_ID', '0'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),

        gazebo_server,

        TimerAction(
            period=3.0,
            actions=[gazebo_gui]
        ),

        TimerAction(
            period=5.0,
            actions=[spawn_robot]
        ),

        bridge,
        controller,
        perception,
        odometry,
        robot_state_publisher,
        laser_tf,
        imu_tf,
        imu_filter,
        ekf,
    ])
