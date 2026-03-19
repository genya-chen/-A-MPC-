from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='path_planner',
            executable='path_planner_node',
            name='path_planner_node',
            output='screen',
            parameters=[{
                'grid_resolution': 0.5,
                'arc_interval': 0.1,
                'map_width': 30,
                'map_height': 20,
            }],
        ),
    ])
