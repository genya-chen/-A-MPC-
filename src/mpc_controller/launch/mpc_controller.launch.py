from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mpc_controller',
            executable='mpc_controller_node',
            name='mpc_controller_node',
            output='screen',
            parameters=[{
                'Np': 20,
                'Nc': 2,
                'T': 0.05,
                'Q': [10.0, 10.0, 1.0],
                'R': [0.1, 0.1],
                'v_max': 1.2,
                'v_min': 0.0,
                'omega_max': 1.2,
                'omega_min': -1.2,
                'goal_tolerance': 0.15,
            }],
        ),
    ])
