#!/usr/bin/env python3
"""Compatibility entry point for the native high-rate sensor input bridge."""
import os
import sys

from ament_index_python.packages import get_package_prefix


if __name__ == '__main__':
    executable = os.path.join(get_package_prefix('go2_bridge'), 'lib', 'go2_bridge',
                              'sensor_input_bridge_node')
    os.execv(executable, [executable, *sys.argv[1:]])
