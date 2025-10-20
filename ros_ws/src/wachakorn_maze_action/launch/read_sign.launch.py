import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Get the package's share directory
    package_share_dir = get_package_share_directory('wachakorn_maze_action')

    # Define the path to the configuration file
    segment_model_path = os.path.join(
        package_share_dir, 'models', 'segment_model.pt'
    )
    classify_model_path = os.path.join(
        package_share_dir, 'models', 'classify_model.pt'
    )

    # Define the Node
    bt_executor_node = Node(
        package='wachakorn_maze_action',
        executable='read_sign',
        parameters=[
            {'segment_model_path': segment_model_path},
            {'classify_model_path': classify_model_path},
        ],
        output='screen',
    )

    # Return the LaunchDescription
    return LaunchDescription([bt_executor_node])
