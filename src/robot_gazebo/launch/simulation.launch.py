import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_gazebo      = get_package_share_directory('robot_gazebo')
    pkg_planner     = get_package_share_directory('path_planner')
    pkg_mpc         = get_package_share_directory('mpc_controller')
    pkg_aligner     = get_package_share_directory('heading_aligner')

    # 1. Gazebo 仿真环境 + 机器人
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'gazebo.launch.py')
        ),
    )

    # 2. 路径规划节点（延迟3s等待Gazebo启动）
    planner_launch = TimerAction(
        period=3.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_planner, 'launch', 'path_planner.launch.py')
            ),
        )]
    )

    # 3. 航向对齐节点（延迟4s）
    aligner_launch = TimerAction(
        period=4.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_aligner, 'launch', 'heading_aligner.launch.py')
            ),
        )]
    )

    # 4. MPC 控制器节点（延迟4s）
    mpc_launch = TimerAction(
        period=4.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_mpc, 'launch', 'mpc_controller.launch.py')
            ),
        )]
    )

    # 5. RViz（延迟5s）
    rviz_launch = TimerAction(
        period=5.0,
        actions=[Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
        )]
    )

    # 静态 TF: map → odom（仿真中两者重合）
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    )

    return LaunchDescription([
        static_tf,
        gazebo_launch,
        planner_launch,
        aligner_launch,
        mpc_launch,
        # rviz_launch,
    ])
