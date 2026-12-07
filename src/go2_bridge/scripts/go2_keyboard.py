#!/usr/bin/env python3
"""Interactive Jetson keyboard. Run with ros2 run in an SSH TTY."""
import fcntl
import json
import math
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class Keyboard(Node):
    def __init__(self):
        super().__init__('go2_keyboard')
        self.mode = 'PAUSED'
        self.velocity = (0.0, 0.0, 0.0)
        self.last_key = -math.inf
        self.last_action = -math.inf
        self.exiting = False
        self.pending = []
        self.exit_future = None
        self.speed = float(self.declare_parameter('linear_speed', 0.3).value)
        self.side_speed = float(self.declare_parameter('lateral_speed', 0.2).value)
        self.yaw_speed = float(self.declare_parameter('yaw_speed', 0.5).value)
        if not all(math.isfinite(v) and v > 0 for v in (self.speed, self.side_speed, self.yaw_speed)):
            raise ValueError('Keyboard speeds must be finite and positive')
        self.commands = self.create_publisher(TwistStamped, '/execution/manual_command', 1)
        self.heartbeat = self.create_publisher(Bool, '/execution/keyboard_alive', 1)
        self.create_subscription(String, '/execution/status', self.on_status, 1)
        actions = ('manual', 'resume', 'soft_estop', 'reset_soft_estop', 'stop')
        self.action_clients = {name: self.create_client(Trigger, '/go2_cmd_vel_bridge_node/' + name)
                        for name in actions}
        self.create_timer(0.1, self.beat)
        self.create_timer(0.02, self.tick)
        self.get_logger().info('M manual / P auto (new goal) / SPACE soft estop / R reset / ESC exit')
        self.get_logger().info('W/S forward/back, A/D left/right, Q/E yaw. Focus this terminal; repeat keys to move')

    def on_status(self, message):
        try:
            status = json.loads(message.data)
            mode = status['mode']
            if mode != self.mode:
                self.velocity = (0.0, 0.0, 0.0)
                self.last_key = -math.inf
            self.mode = mode
            report = (mode, status['dry_run'], status['slam_ready'], status['stop_pending'])
            if report != getattr(self, 'last_report', None):
                self.get_logger().info('mode=%s dry_run=%s SLAM=%s stop_pending=%s' % report)
                self.last_report = report
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning('Invalid execution status')

    def request(self, action):
        client = self.action_clients[action]
        if not client.service_is_ready():
            self.get_logger().warning('Execution service unavailable: ' + action)
            return None
        future = client.call_async(Trigger.Request())
        self.pending.append(future)
        return future

    def beat(self):
        self.heartbeat.publish(Bool(data=not self.exiting))

    def stop_and_exit(self):
        self.exiting = True
        self.velocity = (0.0, 0.0, 0.0)
        self.heartbeat.publish(Bool(data=False))
        self.exit_future = self.request('stop')

    def tick(self):
        if self.exiting:
            return
        try:
            readable, _, _ = select.select([sys.stdin], [], [], 0)
            if readable:
                text = os.read(sys.stdin.fileno(), 64).decode('utf-8', errors='ignore')
                if not text:
                    self.stop_and_exit()
                    return
                for key in text.lower():
                    self.key(key)
                    if self.exiting:
                        return
        except (OSError, ValueError):
            self.stop_and_exit()
            return
        for future in list(self.pending):
            if future.done():
                try:
                    result = future.result()
                    self.get_logger().info(('OK ' if result.success else 'REJECTED ') + result.message)
                except Exception as error:
                    self.get_logger().error(str(error))
                self.pending.remove(future)
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'scan_body_reference'
        if self.mode == 'MANUAL' and time.monotonic() - self.last_key <= 0.25:
            command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = self.velocity
        self.commands.publish(command)

    def key(self, key):
        if key in ('\x1b', '\x03'):
            self.stop_and_exit()
            return
        actions = {'m': 'manual', 'p': 'resume', ' ': 'soft_estop', 'r': 'reset_soft_estop'}
        current = time.monotonic()
        if key in actions:
            self.velocity = (0.0, 0.0, 0.0)
            self.last_key = -math.inf
            if key == ' ' or current - self.last_action > 0.3:
                self.request(actions[key])
                self.last_action = current
            return
        movement = {'w': (self.speed, 0., 0.), 's': (-self.speed, 0., 0.),
                    'a': (0., self.side_speed, 0.), 'd': (0., -self.side_speed, 0.),
                    'q': (0., 0., self.yaw_speed), 'e': (0., 0., -self.yaw_speed)}
        if self.mode == 'MANUAL' and key in movement:
            self.velocity, self.last_key = movement[key], current


def main():
    if not sys.stdin.isatty():
        raise SystemExit('Keyboard requires an interactive TTY. Use ssh -t and ros2 run')
    lock = open('/tmp/go2_keyboard.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit('Another keyboard session is already running')
    original = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = None
    try:
        node = Keyboard()
        for signum in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            signal.signal(signum, lambda *_: node.stop_and_exit())
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok() and not node.exiting:
            rclpy.spin_once(node, timeout_sec=0.05)
        deadline = time.monotonic() + 0.3
        while rclpy.ok() and node.exit_future is not None and not node.exit_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, original)
        except termios.error:
            pass
        if node is not None:
            node.heartbeat.publish(Bool(data=False))
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    main()
