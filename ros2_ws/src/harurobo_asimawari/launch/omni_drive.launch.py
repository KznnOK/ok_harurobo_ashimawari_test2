import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('harurobo_asimawari')
    default_params = os.path.join(pkg_share, 'config', 'omni_drive.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to the parameter YAML file.',
    )
    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='socketcan',
        description='python-can interface (socketcan for real hardware, virtual for dry-run).',
    )
    can_channel_arg = DeclareLaunchArgument(
        'can_channel',
        default_value='can0',
        description='CAN channel name (e.g. can0).',
    )
    imu_port_arg = DeclareLaunchArgument(
        'imu_port',
        default_value='/dev/ttyACM0',
        description='Serial port for ESP32-S3 + BNO055 IMU board.',
    )
    use_joy_arg = DeclareLaunchArgument(
        'use_joy',
        default_value='true',
        description='Launch joy_node alongside the drive nodes.',
    )
    use_imu_arg = DeclareLaunchArgument(
        'use_imu',
        default_value='true',
        description='Launch imu_serial_node for field-centric control.',
    )
    use_web_gui_arg = DeclareLaunchArgument(
        'use_web_gui',
        default_value='true',
        description='Launch 2D Web visualizer GUI (http://localhost:8765).',
    )
    web_port_arg = DeclareLaunchArgument(
        'web_port',
        default_value='8765',
        description='HTTP port for the 2D Web visualizer.',
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        condition=IfCondition(LaunchConfiguration('use_joy')),
        parameters=[{
            'autorepeat_rate': 20.0,
            'deadzone': 0.05,
        }],
        output='screen',
    )

    imu_serial_node = Node(
        package='harurobo_asimawari',
        executable='imu_serial_node',
        name='imu_serial_node',
        condition=IfCondition(LaunchConfiguration('use_imu')),
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'serial_port': LaunchConfiguration('imu_port'),
            },
        ],
        output='screen',
    )

    field_teleop_node = Node(
        package='harurobo_asimawari',
        executable='field_teleop_node',
        name='field_teleop_node',
        parameters=[LaunchConfiguration('params_file')],
        output='screen',
    )

    omni_drive_node = Node(
        package='harurobo_asimawari',
        executable='omni_drive_node',
        name='omni_drive_node',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'can_interface': LaunchConfiguration('can_interface'),
                'can_channel': LaunchConfiguration('can_channel'),
            },
        ],
        output='screen',
    )

    web_visualizer_node = Node(
        package='harurobo_asimawari',
        executable='web_visualizer_node',
        name='web_visualizer_node',
        condition=IfCondition(LaunchConfiguration('use_web_gui')),
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'http_port': LaunchConfiguration('web_port'),
            },
        ],
        output='screen',
    )

    return LaunchDescription([
        params_file_arg,
        can_interface_arg,
        can_channel_arg,
        imu_port_arg,
        use_joy_arg,
        use_imu_arg,
        use_web_gui_arg,
        web_port_arg,
        joy_node,
        imu_serial_node,
        field_teleop_node,
        omni_drive_node,
        web_visualizer_node,
    ])
