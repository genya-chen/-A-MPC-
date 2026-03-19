from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='heading_aligner',
            executable='heading_aligner_node',
            name='heading_aligner_node',
            output='screen',
            parameters=[{
                'epsilon_theta': 0.1,
                'omega_align': 0.3,
                'control_rate': 20.0,
            }],
        ),
    ])
