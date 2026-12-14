#!/usr/bin/env python3
"""Start keyboard teleoperation on the current Gazebo drive session."""

import json
import os
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def wait_for_input():
    status = {}

    def update_status(message):
        nonlocal status
        status = json.loads(message.data)

    with rclpy.init():
        node = rclpy.create_node('rusty_gazebo_teleop')
        try:
            node.create_subscription(String, '/rusty_balance_startup/status', update_status,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            deadline = time.monotonic() + 35.0
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if status.get('state') == 'ready':
                    topic = status['input']
                    if topic.startswith('/rusty/teleop/'):
                        return topic
                    raise RuntimeError('Keyboard teleop requires the Gazebo drive phase')
                if status.get('state') == 'failed':
                    raise RuntimeError(f"Gazebo startup failed: {status.get('reason')}")
        finally:
            node.destroy_node()
    raise RuntimeError('No ready Gazebo drive session found')


def main():
    try:
        topic = wait_for_input()
        package = 'teleop_twist_keyboard'
        executable = Path(get_package_prefix(package)) / 'lib' / package / package
        os.execv(executable, [str(executable), '--ros-args', '-p', 'stamped:=true',
                             '-p', 'use_sim_time:=true', '-p', 'speed:=0.03', '-p', 'turn:=0.15',
                             '-r', f'cmd_vel:={topic}'])
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    except (OSError, RuntimeError) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
