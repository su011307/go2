#!/usr/bin/env python3
"""Receive the project's display stream and send RViz goals over one SSH process."""
import argparse
import collections
import json
import math
import os
import shlex
import shutil
import subprocess
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.set_message import set_message_fields
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from wire import receive


STARTUP_TIMEOUT = 15.0

TOPICS = {
    '/go2/planning/cloud': PointCloud2,
    '/grid_map/occupancy': PointCloud2,
    '/grid_map/occupancy_inflate': PointCloud2,
    '/optimal_list': Marker,
    '/goal_point': Marker,
    '/go2/view/robot_pose': Marker,
    '/go2/input_status': String,
    '/execution/status': String,
}


class LocalViewer(Node):
    def __init__(self, host, remote_workspace):
        super().__init__('go2_local_viewer')
        self.pending = collections.OrderedDict()
        self.lock = threading.Lock()
        self.closed = False
        self.last_received = time.monotonic()
        self.connected = False
        persistent = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.display_pubs = {topic: self.create_publisher(message_type, topic,
                           persistent if message_type is String else 10)
                           for topic, message_type in TOPICS.items()}
        self.create_subscription(PoseStamped, '/move_base_simple/goal', self.on_goal, 1)
        command = (
            'cd ' + shlex.quote(remote_workspace) +
            ' && source /opt/ros/humble/setup.bash && source install/setup.bash'
            ' && export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1 RCUTILS_LOGGING_USE_STDOUT=0'
            ' && exec ros2 run go2_bridge stream_ros2.py')
        remote_shell = shlex.join(['/bin/bash', '--noprofile', '--norc', '-c', command])
        ssh_command = ['sshpass', '-p', '123', 'ssh', '-T',
                       '-o', 'ConnectTimeout=10', '-o', 'NumberOfPasswordPrompts=1',
                       '-o', 'ServerAliveInterval=1', '-o', 'ServerAliveCountMax=3']
        if os.environ.get('GO2_SSH_PORT'):
            ssh_command.extend(['-p', os.environ['GO2_SSH_PORT']])
        self.ssh = subprocess.Popen(ssh_command + ['--', host, remote_shell],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    start_new_session=True)
        self.reader = threading.Thread(target=self.read_stream, daemon=True)
        self.reader.start()
        self.create_timer(0.05, self.publish_pending)

    def wait_for_stream(self):
        self.get_logger().info('Waiting for SSH display stream before opening RViz2...')
        deadline = time.monotonic() + STARTUP_TIMEOUT
        while rclpy.ok():
            status = self.ssh.poll()
            if status is not None:
                self.get_logger().error('SSH display startup failed (exit code %s)' % status)
                return False
            if self.closed:
                return False
            if self.connected:
                self.get_logger().info('SSH display stream ready; opening RViz2')
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self.get_logger().error('SSH display startup timed out after %.0f seconds' % STARTUP_TIMEOUT)
                return False
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
        return False

    def read_stream(self):
        try:
            while not self.closed:
                metadata, payload = receive(self.ssh.stdout)
                self.last_received = time.monotonic()
                if metadata['kind'] == 'heartbeat':
                    self.connected = True
                    continue
                if metadata['kind'] == 'goal_ack':
                    self.get_logger().info('Jetson received goal: %s' % metadata['message'])
                    continue
                topic = metadata['topic']
                if metadata['kind'] != 'message' or topic not in TOPICS:
                    continue
                message = metadata['message']
                marker_id = (message.get('ns'), message.get('id')) if TOPICS[topic] is Marker else None
                with self.lock:
                    self.pending[(topic, marker_id)] = (message, payload)
                self.connected = True
        except (EOFError, OSError, ValueError, TypeError, KeyError) as error:
            if not self.closed:
                self.get_logger().error('SSH display ended: ' + str(error))
            self.closed = True

    def publish_pending(self):
        if self.connected and time.monotonic() - self.last_received > 5.0:
            self.get_logger().error('SSH display timed out. Restart the viewer to reconnect')
            self.closed = True
            return
        with self.lock:
            pending = self.pending
            self.pending = collections.OrderedDict()
        try:
            for (topic, _), (fields, payload) in pending.items():
                message = TOPICS[topic]()
                # Standard display messages can gain optional fields between ROS releases.
                fields = {name: value for name, value in fields.items()
                          if name in message.get_fields_and_field_types()}
                set_message_fields(message, fields)
                if isinstance(message, PointCloud2):
                    message.data = payload
                if hasattr(message, 'header'):
                    if message.header.frame_id != 'world':
                        continue
                    message.header.stamp = self.get_clock().now().to_msg()
                self.display_pubs[topic].publish(message)
        except (ValueError, TypeError, AttributeError, AssertionError) as error:
            self.get_logger().error('Display message rejected: ' + str(error))
            self.closed = True

    def on_goal(self, message):
        p = message.pose.position
        if self.closed or not self.connected or time.monotonic() - self.last_received > 5.0:
            self.get_logger().warning('Goal rejected: SSH display is disconnected')
            return
        if message.header.frame_id != 'world' or not all(map(math.isfinite, (p.x, p.y))):
            self.get_logger().warning('Goal must contain finite coordinates in world')
            return
        packet = dict(kind='goal', frame_id='world', x=p.x, y=p.y)
        try:
            self.ssh.stdin.write((json.dumps(packet, allow_nan=False) + '\n').encode())
            self.ssh.stdin.flush()
        except OSError as error:
            self.get_logger().error('Goal send failed: ' + str(error))
            self.closed = True

    def close(self):
        self.closed = True
        with self.lock:
            self.pending.clear()
        try:
            self.ssh.stdin.close()
        except OSError:
            pass
        try:
            self.ssh.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            # sshpass forwards SIGTERM to its SSH child before exiting.
            self.ssh.terminate()
            try:
                self.ssh.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.ssh.kill()
                self.ssh.wait()
        self.reader.join(timeout=1.0)
        self.ssh.stdout.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('host', help='SSH user@jetson or SSH host alias')
    parser.add_argument('remote_workspace', help='Absolute workspace path on Jetson')
    args = parser.parse_args()
    if shutil.which('sshpass') is None:
        parser.error('sshpass is required; install it with: sudo apt-get install sshpass')
    os.environ.setdefault('ROS_DOMAIN_ID', '20')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[])
    node = None
    rviz = None
    try:
        node = LocalViewer(args.host, args.remote_workspace)
        if not node.wait_for_stream():
            return 1
        config = os.path.join(get_package_share_directory('go2_bridge'), 'rviz', 'go2_planning.rviz')
        rviz = subprocess.Popen(['rviz2', '-d', config])
        while rclpy.ok() and not node.closed and node.ssh.poll() is None and rviz.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except OSError as error:
        rclpy.logging.get_logger('go2_local_viewer').error('Viewer startup failed: ' + str(error))
        return 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rviz is not None and rviz.poll() is None:
            rviz.terminate()
            try:
                rviz.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                rviz.kill()
                rviz.wait()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
