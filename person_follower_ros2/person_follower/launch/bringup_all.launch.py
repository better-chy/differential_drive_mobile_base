import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    follower_share = get_package_share_directory('person_follower')

    use_camera_arg = DeclareLaunchArgument(
        'use_camera',
        default_value='true',
        description='Launch Orbbec Gemini 305 (orbbec_camera gemini_301_series.launch.py).',
    )
    use_chassis_arg = DeclareLaunchArgument(
        'use_chassis',
        default_value='true',
        description='Launch chassis_driver (chassis.launch.py).',
    )
    follower_params_arg = DeclareLaunchArgument(
        'follower_params',
        default_value=os.path.join(follower_share, 'config', 'follower.yaml'),
        description='Parameter file for person_follower_node.',
    )
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='',
        description='Optional override for YOLO11 model path.',
    )
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/chassis_can',
        description='USB-CAN-A serial port passed to chassis_driver when needed.',
    )

    actions = [
        use_camera_arg,
        use_chassis_arg,
        follower_params_arg,
        model_path_arg,
        serial_port_arg,
    ]

    # Include Orbbec Gemini 305 camera launch if orbbec_camera is installed.
    try:
        orbbec_share = get_package_share_directory('orbbec_camera')
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(orbbec_share, 'launch', 'gemini_301_series.launch.py')
            ),
            condition=IfCondition(LaunchConfiguration('use_camera')),
            launch_arguments={
                'depth_registration': 'true',
                'enable_color': 'true',
                'enable_depth': 'true',
                'color_width': '848',
                'color_height': '480',
                'color_fps': '30',
                'depth_width': '848',
                'depth_height': '480',
                'depth_fps': '30',
            }.items(),
        )
        actions.append(camera_launch)
    except Exception:
        # Allows launching with use_camera:=false on machines without orbbec_camera.
        pass

    # Include chassis_driver launch if installed.
    try:
        chassis_share = get_package_share_directory('chassis_driver')
        chassis_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(chassis_share, 'launch', 'chassis.launch.py')
            ),
            condition=IfCondition(LaunchConfiguration('use_chassis')),
            launch_arguments={
                'use_robot_state_publisher': 'false',
            }.items(),
        )
        actions.append(chassis_launch)
    except Exception:
        pass

    follower_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(follower_share, 'launch', 'follower.launch.py')
        ),
        launch_arguments={
            'params_file': LaunchConfiguration('follower_params'),
            'model_path': LaunchConfiguration('model_path'),
        }.items(),
    )
    actions.append(follower_launch)

    return LaunchDescription(actions)
