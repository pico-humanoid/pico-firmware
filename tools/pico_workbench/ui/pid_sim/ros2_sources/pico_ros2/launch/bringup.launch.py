"""Launch the PICO IMU and MCU drivers."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# ROS loads this launch file by path, so resolve the helper beside it.
_logging_spec = spec_from_file_location(
    '_bringup_logging', Path(__file__).with_name('_bringup_logging.py'),
)
_logging = module_from_spec(_logging_spec)
_logging_spec.loader.exec_module(_logging)


def _launch_imu(context):
    overrides = {}
    port = LaunchConfiguration('imu_port').perform(context)
    if port:
        overrides['port'] = port
    baudrate = LaunchConfiguration('imu_baudrate').perform(context)
    if baudrate:
        overrides['baudrate'] = int(baudrate)

    parameters = [LaunchConfiguration('imu_params_file')]
    if overrides:
        parameters.append(overrides)

    return Node(
        package='pico_ros2',
        executable='imu_driver',
        name='imu_driver',
        parameters=parameters,
        **_logging.node_options(),
    )


def _launch_mcu(context):
    overrides = {
        'enable_mit_commands': True,
        'publish_diagnostics': False,
    }
    timeout = LaunchConfiguration('mcu_timeout').perform(context)
    if timeout:
        overrides['read_timeout_s'] = float(timeout)
    port = LaunchConfiguration('mcu_port').perform(context)
    if port:
        overrides['port'] = port
    baudrate = LaunchConfiguration('mcu_baudrate').perform(context)
    if baudrate:
        overrides['baudrate'] = int(baudrate)

    return Node(
        package='pico_ros2',
        executable='mcu_driver',
        name='mcu_driver',
        parameters=[LaunchConfiguration('mcu_params_file'), overrides],
        **_logging.node_options(),
    )


def _launch_drivers(context):
    nodes = []
    if IfCondition(LaunchConfiguration('enable_imu')).evaluate(context):
        nodes.append(_launch_imu(context))
    if IfCondition(LaunchConfiguration('enable_mcu')).evaluate(context):
        nodes.append(_launch_mcu(context))

    return _logging.readiness_handlers(context, nodes) + nodes


def generate_launch_description():
    """Declare the launch arguments and configure both hardware drivers."""
    package_share = FindPackageShare('pico_ros2')

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_imu', default_value='true', description='Start the IMU driver.',
        ),
        DeclareLaunchArgument(
            'enable_mcu', default_value='true', description='Start the MCU driver.',
        ),
        DeclareLaunchArgument(
            'imu_params_file',
            default_value=PathJoinSubstitution([package_share, 'config', 'imu.yaml']),
            description='ROS parameter file for the IMU driver.',
        ),
        DeclareLaunchArgument(
            'mcu_params_file',
            default_value=PathJoinSubstitution([package_share, 'config', 'mcu.yaml']),
            description='ROS parameter file for the MCU driver.',
        ),
        DeclareLaunchArgument(
            'mcu_timeout', default_value='',
            description='Override the MCU read timeout in seconds. Empty uses the YAML value.',
        ),
        DeclareLaunchArgument(
            'imu_port', default_value='',
            description='Override the IMU serial port. Empty uses the YAML value.',
        ),
        DeclareLaunchArgument(
            'mcu_port', default_value='',
            description='Override the MCU serial port. Empty uses the YAML value.',
        ),
        DeclareLaunchArgument(
            'imu_baudrate', default_value='',
            description='Override the IMU target baud rate. Empty uses the YAML value.',
        ),
        DeclareLaunchArgument(
            'mcu_baudrate', default_value='',
            description='Override the MCU serial baud rate. Empty uses the YAML value.',
        ),
        OpaqueFunction(function=_launch_drivers),
    ])
