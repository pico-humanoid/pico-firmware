"""Shared formatting for ROS 2 startup messages."""

import os
import sys


def success_text(message: str) -> str:
    """Color a ready message green when ROS logging enables color."""
    color_setting = os.getenv('RCUTILS_COLORIZED_OUTPUT')
    stream = sys.stdout if os.getenv('RCUTILS_LOGGING_USE_STDOUT') == '1' else sys.stderr
    if color_setting == '1' or (color_setting in (None, '') and stream.isatty()):
        return f'\x1b[32m{message}\x1b[0m'
    return message
