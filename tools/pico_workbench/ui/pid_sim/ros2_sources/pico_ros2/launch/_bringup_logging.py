"""Configure bringup process logs and report when the enabled drivers are ready."""

from launch.actions import LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.substitutions import EnvironmentVariable


def _color_setting():
    return EnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', default_value='1')


def node_options():
    """Show node output in the terminal and save it to the launch log."""
    return {
        'output': 'both',
        'additional_env': {'RCUTILS_COLORIZED_OUTPUT': _color_setting()},
    }


def readiness_handlers(context, nodes):
    """Return handlers for a one-time announcement after every driver reports ready."""
    pending = set(nodes)
    partial_lines = {}
    message = 'All enabled PICO drivers are ready.'
    if _color_setting().perform(context) == '1':
        message = f'\x1b[1;32m{message}\x1b[0m'

    def on_output(event):
        if event.action not in pending:
            return None

        # Launch delivers byte chunks. A readiness message can span multiple events.
        stream = (event.action, event.from_stdout)
        complete_lines, _, partial_lines[stream] = (
            partial_lines.get(stream, b'') + event.text
        ).rpartition(b'\n')
        if b'Ready: first ' in complete_lines:
            pending.remove(event.action)
            if not pending:
                return [LogInfo(msg=message)]
        return None

    def on_exit(_event, _context):
        pending.clear()
        partial_lines.clear()

    handlers = []
    for node in nodes:
        handlers.append(RegisterEventHandler(OnProcessIO(
            target_action=node, on_stdout=on_output, on_stderr=on_output,
        )))
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=node, on_exit=on_exit)))
    return handlers
