import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('person_follower')
    default_params = os.path.join(pkg_share, 'config', 'follower.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to person_follower YAML parameter file.',
    )
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='',
        description='Optional override for YOLO11 model path (.engine/.onnx/.pt).',
    )
    start_enabled_arg = DeclareLaunchArgument(
        'start_enabled',
        default_value='true',
        description='Whether to start following immediately on node launch.',
    )

    parameters = [LaunchConfiguration('params_file')]
    # Empty string override is handled inside the node so YAML default stays intact.
    node = Node(
        package='person_follower',
        executable='person_follower_node',
        name='person_follower_node',
        output='screen',
        parameters=parameters + [{
            'model_path_override': LaunchConfiguration('model_path'),
            'start_enabled': LaunchConfiguration('start_enabled'),
        }],
    )

    return LaunchDescription([
        params_file_arg,
        model_path_arg,
        start_enabled_arg,
        node,
    ])
