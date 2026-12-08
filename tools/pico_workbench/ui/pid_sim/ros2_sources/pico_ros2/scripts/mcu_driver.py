"""Bridge PICO MCU telemetry and MIT commands over one serial connection."""

from math import isfinite, nan
from pathlib import Path
from time import monotonic

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from pico_interfaces.msg import MitCommands
from pico_py.mcu import Mcu, McuRanges, MitCommand, OutOfRange
from ._logging import success_text
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, JointState, Joy
import yaml


_MIT_COMMAND_TOPIC = 'mit_commands'
_COMMAND_POLL_S = 0.005

_TOPICS = (
    ('joint_states', 'joint_states', JointState),
    ('battery', 'battery_state', BatteryState),
    ('joy', 'joy', Joy),
    ('diagnostics', '/diagnostics', DiagnosticArray),
)


class McuDriver(Node):
    """Publish telemetry and optionally forward MIT commands to the MCU."""

    def __init__(self) -> None:
        """Create the ROS node."""
        super().__init__('mcu_driver')

    def run(self) -> None:
        """Load startup configuration and publish until shutdown or a read error."""
        defaults = _read_node_defaults()
        self.declare_parameters('', [
            (name, value, ParameterDescriptor(read_only=True))
            for name, value in defaults.items()
        ])
        params = {name: self.get_parameter(name).value for name in defaults}
        port = params['port']
        baudrate = params['baudrate']
        timeout = params['read_timeout_s']
        if not isfinite(timeout) or timeout <= 0.0:
            raise ValueError('read_timeout_s must be finite and positive')
        self._joints = _joint_mapping(params['joint_slots'], params['joint_names'])
        enable_commands = params['enable_mit_commands']
        command_motors = frozenset(number for number, _ in self._joints)
        if enable_commands and not command_motors:
            raise ValueError('enable_mit_commands requires at least one joint_slots entry')
        ranges, source = _read_ranges(params['ranges_file'])
        self._port = port
        self._baudrate = baudrate
        publishers = {}
        intervals = {}
        logger = self.get_logger()
        logger.info(
            f'Startup configuration: port={port} baudrate={baudrate} '
            f'read_timeout_s={timeout:g} ranges={source} joints={len(self._joints)}'
        )
        logger.info(f'Topic {_MIT_COMMAND_TOPIC}: enabled={enable_commands}')
        for key, topic, message_type in _TOPICS:
            hz = params[f'{key}_hz']
            if not isfinite(hz) or hz < 0.0 or (hz and not isfinite(1.0 / hz)):
                raise ValueError(f'{key}_hz must be zero or a finite positive frequency')
            enabled = params[f'publish_{key}']
            logger.info(f'Topic {topic}: enabled={enabled} max_hz={hz:g}')
            if enabled:
                qos = 10 if key == 'diagnostics' else qos_profile_sensor_data
                publishers[key] = self.create_publisher(message_type, topic, qos)
                intervals[key] = 1.0 / hz if hz else 0.0
        builders = {
            'joint_states': self._joint_state,
            'battery': _battery_state,
            'joy': _joy,
            'diagnostics': self._diagnostics,
        }

        last_published = {}
        ready = False
        try:
            with Mcu(port, baudrate, ranges=ranges) as mcu:
                while self.context.ok():
                    data = self._read_telemetry(mcu, timeout, ready and enable_commands)
                    if data is None or not self.context.ok():
                        break
                    stamp = self.get_clock().now().to_msg()
                    now = monotonic()
                    if not ready:
                        if enable_commands:
                            self.create_subscription(
                                MitCommands,
                                _MIT_COMMAND_TOPIC,
                                lambda message: self._write_mit_commands(message, mcu, command_motors),
                                QoSProfile(
                                    depth=1,
                                    reliability=ReliabilityPolicy.BEST_EFFORT,
                                    durability=DurabilityPolicy.VOLATILE,
                                ),
                            )
                        logger.info(success_text(f'Ready: first valid MCU frame received on {port}'))
                        ready = True
                    for key, publisher in publishers.items():
                        last = last_published.get(key)
                        if last is not None and now - last < intervals[key]:
                            continue
                        message = builders[key](data)
                        if message is not None:
                            message.header.stamp = stamp
                            publisher.publish(message)
                            last_published[key] = now
                    rclpy.spin_once(self, timeout_sec=0.0)
        except OSError as error:
            if self.context.ok():
                raise RuntimeError(f'port={port}: {error}') from error

    def _read_telemetry(self, mcu, timeout, poll_commands):
        if not poll_commands:
            return mcu.read_data(timeout=timeout)

        deadline = monotonic() + timeout
        while self.context.ok():
            remaining = deadline - monotonic()
            if remaining <= 0.0:
                raise TimeoutError(f'no valid MCU frame from {self._port} within {timeout:g} s')
            try:
                return mcu.read_data(timeout=min(remaining, _COMMAND_POLL_S))
            except TimeoutError:
                if self.context.ok() and monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.0)
        return None

    def _write_mit_commands(self, message, mcu, command_motors):
        controller = {}
        try:
            for command in message.commands:
                number = command.motor_id
                if not 0 <= number < 32 or number in controller:
                    raise ValueError(f'invalid or duplicate motor number: {number}')
                if command.valid and number not in command_motors:
                    raise ValueError(f'motor {number} is not configured in joint_slots')
                controller[number] = MitCommand(
                    k_p=command.k_p, k_d=command.k_d, q_r=command.q_r, dq_r=command.dq_r,
                    tau_ff=command.tau_ff, valid=command.valid,
                )
            if any(command.valid for command in controller.values()):
                mcu.write_commands(controller)
        except ValueError as error:
            self.get_logger().warning(f'MIT commands rejected: {error}', throttle_duration_sec=1.0)

    def _joint_state(self, data):
        message = JointState()
        for slot, name in self._joints:
            motor = data.motor[slot]
            if not motor.valid:
                continue
            values = (motor.position, motor.speed, motor.torque)
            if _has_range_marker(values):
                continue
            message.name.append(name)
            message.position.append(motor.position)
            message.velocity.append(motor.speed)
            message.effort.append(motor.torque)
        return message if message.name else None

    def _diagnostics(self, data):
        message = DiagnosticArray()
        message.status.append(_status(
            'serial', True, port=self._port, baudrate=self._baudrate,
        ))
        for slot, name in self._joints:
            motor = data.motor[slot]
            component = f'motor/{slot}'
            if not motor.valid:
                message.status.append(_status(component, False, joint=name))
                continue
            values = (motor.position, motor.speed, motor.torque, motor.temperature)
            message.status.append(_status(
                component, True, motor.error, _has_range_marker(values),
                joint=name, state=motor.state, temperature_c=motor.temperature,
                fault_code=f'0x{motor.error:02X}',
            ))

        board = data.board
        board_values = (board.input_voltage, board.motor_voltage, board.current, board.temperature)
        message.status.append(_status(
            'power_board', board.valid, board.error, _has_range_marker(board_values),
            input_voltage_v=board.input_voltage, motor_voltage_v=board.motor_voltage,
            current_a=board.current, temperature_c=board.temperature,
            state=f'0x{board.state:X}', fault_code=f'0x{board.error:04X}',
        ))

        battery = data.battery
        battery_values = (battery.voltage, battery.current, battery.temperature)
        message.status.append(_status(
            'battery', battery.valid, battery.protection,
            _has_range_marker(battery_values) or not 0 <= battery.soc <= 100,
            voltage_v=battery.voltage, current_a=battery.current,
            temperature_c=battery.temperature, soc_pct=battery.soc,
            protection_code=f'0x{battery.protection:04X}',
        ))

        remote = data.remote
        channels = _channels(remote)
        message.status.append(_status(
            'remote', remote.valid, out_of_range=not _channels_in_range(channels),
            ch1=channels[0], ch2=channels[1], ch3=channels[2], ch4=channels[3],
        ))
        return message


def _joint_mapping(slots, names):
    if len(slots) != len(names):
        raise ValueError('joint_slots and joint_names must have the same length')
    if any(not 0 <= slot < 32 for slot in slots):
        raise ValueError('joint_slots must be in the range 0..31')
    if any(not name or name.strip() != name for name in names):
        raise ValueError('joint_names must be non-empty and have no surrounding whitespace')
    if len(set(slots)) != len(slots) or len(set(names)) != len(names):
        raise ValueError('joint_slots and joint_names must each be unique')
    return tuple(zip(slots, names))


def _read_node_defaults():
    path = Path(get_package_share_directory('pico_ros2')) / 'config' / 'mcu.yaml'
    try:
        with path.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        node_config = config.get('mcu_driver') if isinstance(config, dict) else None
        defaults = node_config.get('ros__parameters') if isinstance(node_config, dict) else None
        if not isinstance(defaults, dict):
            raise ValueError('expected an mcu_driver.ros__parameters mapping')
        required = {
            'port', 'baudrate', 'read_timeout_s', 'enable_mit_commands',
            'joint_slots', 'joint_names',
        }
        for key, _, _ in _TOPICS:
            required.update((f'publish_{key}', f'{key}_hz'))
        missing = required - defaults.keys()
        if missing:
            raise ValueError(f'missing parameters: {", ".join(sorted(missing))}')
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise ValueError(f'Cannot load MCU defaults from {path}: {error}') from error
    defaults.setdefault('ranges_file', 'ranges.yaml')
    return defaults


def _read_ranges(filename):
    if not filename.strip():
        return None, 'SDK defaults'
    path = Path(filename)
    if not path.is_absolute():
        path = Path(get_package_share_directory('pico_ros2')) / 'config' / path
    try:
        with path.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        if not isinstance(config, dict) or 'mcu_ranges' not in config:
            raise ValueError('expected an mcu_ranges mapping')
        ranges = McuRanges.from_mapping(config['mcu_ranges'])
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise ValueError(f'Cannot load MCU ranges from {path}: {error}') from error
    return ranges, str(path)


def _has_range_marker(values):
    return any(isinstance(value, OutOfRange) for value in values)


def _battery_state(data):
    battery = data.battery
    if not battery.valid or isinstance(battery.voltage, OutOfRange):
        return None
    message = BatteryState()
    message.present = True
    message.voltage = battery.voltage
    message.current = nan if isinstance(battery.current, OutOfRange) else battery.current
    message.temperature = (
        nan if isinstance(battery.temperature, OutOfRange) else battery.temperature
    )
    message.percentage = battery.soc / 100.0 if 0 <= battery.soc <= 100 else nan
    message.charge = message.capacity = message.design_capacity = nan
    return message


def _channels(remote):
    return remote.ch1, remote.ch2, remote.ch3, remote.ch4


def _channels_in_range(channels):
    return all(-100 <= value <= 100 for value in channels)


def _joy(data):
    channels = _channels(data.remote)
    if not data.remote.valid or not _channels_in_range(channels):
        return None
    message = Joy()
    message.axes = [value / 100.0 for value in channels]
    return message


def _status(component, valid, fault=0, out_of_range=False, **details):
    status = DiagnosticStatus()
    status.name = f'mcu/{component}'
    status.hardware_id = 'pico_mcu'
    if not valid:
        status.level = DiagnosticStatus.STALE
        status.message = 'Feedback unavailable'
    elif fault:
        status.level = DiagnosticStatus.ERROR
        status.message = 'Device reported a fault'
    elif out_of_range:
        status.level = DiagnosticStatus.WARN
        status.message = 'Measurement out of range'
    else:
        status.level = DiagnosticStatus.OK
        status.message = 'Receiving telemetry'
    status.values = [KeyValue(key='valid', value=str(valid).lower())]
    status.values.extend(
        KeyValue(key=key, value=value.value if isinstance(value, OutOfRange) else str(value))
        for key, value in details.items()
    )
    return status


def main(args=None) -> int:
    """Run the MCU driver and return a nonzero status on failure."""
    rclpy.init(args=args)
    node = None
    try:
        node = McuDriver()
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, OSError, ParameterException, PackageNotFoundError, ValueError) as error:
        logger = node.get_logger() if node is not None else get_logger('mcu_driver')
        logger.error(f'MCU driver exiting: {error}')
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
