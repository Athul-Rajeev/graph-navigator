import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    packageDir = get_package_share_directory('graph_nav_package')
    graphmlFilePath = os.path.join(packageDir, 'graphs', 'path.graphml')

    graphNavigatorNode = Node(
        package='graph_nav_package',
        executable='graph_navigator_node',
        name='graph_navigator_node',
        output='screen',
        parameters=[{
            'lookahead_distance': 1.0,
            'max_linear_velocity': 0.5,
            'deceleration_radius': 1.0,
            'min_linear_velocity': 0.05,
            'min_turn_reduction': 0.3,
            'max_angular_velocity': 2.0,
            'graphml_path': graphmlFilePath,
            'use_sim_time': True
        }]
    )

    return LaunchDescription([
        graphNavigatorNode
    ])