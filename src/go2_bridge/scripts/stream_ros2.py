#!/usr/bin/python3
"""ROS2 display topics over SSH; adapted from LKD's local_viewer stream."""
import collections
import json
import math
import queue
import signal
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from wire import encode


class Writer:
    def __init__(self):
        self.pending = collections.OrderedDict()
        self.condition = threading.Condition()
        self.closed = False
        threading.Thread(target=self.run, daemon=True).start()

    def put(self, topic, message=None, payload=b'', kind='message'):
        with self.condition:
            marker_id = (message.get('ns'), message.get('id')) if isinstance(message, dict) and 'ns' in message else None
            self.pending[(topic, marker_id)] = (dict(protocol=1, kind=kind, topic=topic, message=message), payload)
            self.condition.notify()

    def run(self):
        try:
            while not self.closed:
                with self.condition:
                    self.condition.wait_for(lambda: self.closed or self.pending)
                    if self.closed:
                        return
                    _, (meta, payload) = self.pending.popitem(last=False)
                sys.stdout.buffer.write(encode(meta, payload))
                sys.stdout.buffer.flush()
        except (BrokenPipeError, OSError, ValueError):
            self.closed = True


class Stream(Node):
    def __init__(self, writer):
        super().__init__('go2_display_stream')
        self.writer = writer
        self.goals = queue.Queue(maxsize=5)
        self.last_cloud = {}
        self.goal_pub = self.create_publisher(PoseStamped, '/move_base_simple/goal', 1)
        persistent = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ['/optimal_list', '/goal_point']:
            self.create_subscription(Marker, topic, lambda m, t=topic: self.message(t, m), 10)
        self.create_subscription(Odometry, '/LIO/odom_vehicle', self.pose, qos_profile_sensor_data)
        self.create_subscription(String, '/go2/input_status', lambda m: self.message('/go2/input_status', m), persistent)
        self.create_subscription(String, '/execution/status', lambda m: self.message('/execution/status', m), 1)
        for topic in ['/go2/planning/cloud', '/grid_map/occupancy', '/grid_map/occupancy_inflate']:
            self.create_subscription(PointCloud2, topic, lambda m, t=topic: self.cloud(t, m), qos_profile_sensor_data)
        self.create_timer(.05, self.publish_goals)
        self.create_timer(1.0, lambda: writer.put('heartbeat', kind='heartbeat'))
        threading.Thread(target=self.read_goals, daemon=True).start()

    def message(self, topic, message):
        self.writer.put(topic, message_to_ordereddict(message))

    def pose(self, message):
        marker = Marker()
        marker.header = message.header
        marker.ns, marker.id, marker.type = 'go2_pose', 0, Marker.ARROW
        marker.pose = message.pose.pose
        marker.scale.x, marker.scale.y, marker.scale.z = 0.5, 0.08, 0.08
        marker.color.g, marker.color.a = 1.0, 1.0
        marker.lifetime.sec = 1
        self.message('/go2/view/robot_pose', marker)

    def cloud(self, topic, message):
        now = time.monotonic()
        if now-self.last_cloud.get(topic, 0) < .5:
            return
        self.last_cloud[topic] = now
        metadata = dict(header=message_to_ordereddict(message.header), height=message.height,
                        width=message.width, fields=[message_to_ordereddict(f) for f in message.fields],
                        is_bigendian=message.is_bigendian, point_step=message.point_step,
                        row_step=message.row_step, is_dense=message.is_dense)
        self.writer.put(topic, metadata, bytes(message.data))

    def read_goals(self):
        while not self.writer.closed:
            line = sys.stdin.buffer.readline(2049)
            if not line:
                self.writer.closed = True
                with self.writer.condition:
                    self.writer.condition.notify_all()
                return
            try:
                data = json.loads(line)
                if len(line) > 2048 or data.get('kind') != 'goal' or data.get('frame_id') != 'world':
                    continue
                if not all(math.isfinite(float(data[k])) for k in ['x', 'y']):
                    continue
                self.goals.put_nowait(data)
            except (ValueError, TypeError, KeyError, queue.Full):
                pass

    def publish_goals(self):
        while not self.goals.empty():
            data = self.goals.get_nowait()
            goal = PoseStamped()
            goal.header.frame_id = 'world'
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y = float(data['x']), float(data['y'])
            goal.pose.orientation.w = 1.0
            self.goal_pub.publish(goal)
            self.writer.put('goal_ack', dict(x=goal.pose.position.x, y=goal.pose.position.y), kind='goal_ack')


def main():
    rclpy.init()
    writer = Writer()
    node = Stream(writer)
    try:
        while rclpy.ok() and not writer.closed:
            rclpy.spin_once(node, timeout_sec=.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        writer.closed = True
        with writer.condition:
            writer.condition.notify_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
