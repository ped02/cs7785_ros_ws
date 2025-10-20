import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Get the package's share directory
    package_share_dir = get_package_share_directory('wachakorn_maze_behavior')

    # Define the path to the configuration file
    config_file_path = os.path.join(
        package_share_dir, 'config', 'test_tree_params.yaml'
    )

    # Define the Node
    bt_executor_node = Node(
        package='wachakorn_maze_behavior',
        executable='bt_executor',
        name='bt_executor',
        parameters=[config_file_path],
        output='screen',
    )

    # Return the LaunchDescription
    return LaunchDescription([bt_executor_node])
