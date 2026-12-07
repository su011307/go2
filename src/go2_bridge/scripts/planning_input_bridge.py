#!/usr/bin/env python3
"""Pair world clouds with SLAM poses without modifying the SLAM or planner packages.

Pose matching and rigid offsets follow the LKD voxel_slam_adapter.py approach.
The current SLAM exposes TF only. LKD odometry and health can also be selected.
"""
import collections
import copy
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, Header, String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def multiply(a, b):
    x, y, z, w = a
    u, v, s, t = b
    return (w*u+x*t+y*s-z*v, w*v-x*s+y*t+z*u,
            w*s+x*v-y*u+z*t, w*t-x*u-y*v-z*s)


def shifted_pose(odom, offset, rotation, child, stamp):
    output = copy.deepcopy(odom)
    output.header.frame_id = 'world'
    output.header.stamp = copy.deepcopy(stamp)
    output.child_frame_id = child
    p, q = output.pose.pose.position, output.pose.pose.orientation
    orientation = (q.x, q.y, q.z, q.w)
    delta = multiply(multiply(orientation, (*offset, 0.0)), (-q.x, -q.y, -q.z, q.w))
    p.x, p.y, p.z = p.x+delta[0], p.y+delta[1], p.z+delta[2]
    q.x, q.y, q.z, q.w = multiply(orientation, rotation)
    return output


class PlanningInputBridge(Node):
    def __init__(self):
        super().__init__('planning_input_bridge')
        parameter = lambda name, value: self.declare_parameter(name, value).value
        self.pose_source = parameter('pose_source', 'tf')
        self.source_frame = parameter('source_frame', 'camera_init')
        self.body_frame = parameter('slam_body_frame', 'aft_mapped')
        self.body_offset = parameter('imu_to_body_xyz', [0.0, 0.0, 0.0])
        self.body_rotation = parameter('imu_to_body_xyzw', [0.0, 0.0, 0.0, 1.0])
        self.lidar_offset = parameter('imu_to_lidar_xyz', [-0.011, -0.02329, 0.04412])
        self.lidar_rotation = parameter('imu_to_lidar_xyzw', [0.0, 0.0, 0.0, 1.0])
        self.tolerance = float(parameter('pair_tolerance_s', 0.03))
        self.timeout = float(parameter('input_timeout_s', 0.5))
        if self.pose_source not in ('tf', 'odometry'):
            raise ValueError('pose_source must be tf or odometry')
        if not all(math.isfinite(v) and v > 0 for v in (self.tolerance, self.timeout)):
            raise ValueError('Invalid pair tolerance or input timeout')
        for offset in (self.body_offset, self.lidar_offset):
            if len(offset) != 3 or not all(map(math.isfinite, offset)):
                raise ValueError('Offsets must have three finite elements')
        for rotation in (self.body_rotation, self.lidar_rotation):
            if (len(rotation) != 4 or not all(map(math.isfinite, rotation)) or
                    abs(sum(v*v for v in rotation) - 1) > 1e-5):
                raise ValueError('Rotations must be unit xyzw quaternions')
        self.odometry = collections.deque(maxlen=100)
        self.clouds = collections.deque(maxlen=5)
        self.last_pair = -math.inf
        self.last_stamp = -math.inf
        self.last_body = None
        self.velocity = (0.0, 0.0, 0.0)
        self.pairs = 0
        self.health, self.health_received = 'waiting', -math.inf
        self.inhibited = False
        self.body_pub = self.create_publisher(Odometry, 'body_pose', 10)
        self.sensor_pub = self.create_publisher(Odometry, 'sensor_pose', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)
        self.goal_pub = self.create_publisher(PoseStamped, 'planner_goal', 1)
        self.ready_pub = self.create_publisher(Bool, '/go2/input_ready', 1)
        persistent = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/go2/input_status', persistent)
        self.create_subscription(PointCloud2, 'slam_cloud', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, 'goal', self.on_goal, 1)
        self.create_subscription(Empty, '/slam/relocalized', self.on_relocalized, persistent)
        if self.pose_source == 'tf':
            self.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        else:
            self.create_subscription(Odometry, 'slam_odometry', self.on_odometry, qos_profile_sensor_data)
            self.create_subscription(Header, 'slam_health', self.on_health, qos_profile_sensor_data)
        self.static_tf = StaticTransformBroadcaster(self)
        alias = TransformStamped()
        alias.header.stamp = self.get_clock().now().to_msg()
        alias.header.frame_id, alias.child_frame_id = self.source_frame, 'world'
        alias.transform.rotation.w = 1.0
        if self.source_frame != 'world':
            self.static_tf.sendTransform(alias)
        self.base_tf = TransformBroadcaster(self)
        self.create_timer(0.05, self.publish_status)

    def on_relocalized(self, _message):
        self.inhibited = True
        self.get_logger().error('SLAM frame changed. Restart this planning session and select a new goal')

    def on_health(self, message):
        self.health, self.health_received = message.frame_id, time.monotonic()
        if self.health == 'reset':
            self.on_relocalized(message)

    def on_tf(self, message):
        for transform in message.transforms:
            if transform.header.frame_id != self.source_frame or transform.child_frame_id != self.body_frame:
                continue
            odom = Odometry()
            odom.header = transform.header
            odom.child_frame_id = self.body_frame
            t = transform.transform.translation
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = t.x, t.y, t.z
            odom.pose.pose.orientation = transform.transform.rotation
            self.on_odometry(odom)

    def on_odometry(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if (message.header.frame_id != self.source_frame or not all(map(math.isfinite, values)) or
                abs(sum(v*v for v in values[3:]) - 1) > 0.01):
            return
        self.odometry.append(message)
        self.match()

    def on_cloud(self, message):
        if (message.header.frame_id != self.source_frame or not message.width or not message.height or
                message.point_step <= 0 or message.row_step < message.width * message.point_step or
                not {'x', 'y', 'z'} <= {field.name for field in message.fields} or
                len(message.data) < message.row_step * message.height):
            return
        self.clouds.append(message)
        self.match()

    def match(self):
        if self.inhibited or not self.odometry:
            return
        if self.pose_source == 'odometry' and (self.health != 'ok' or
                time.monotonic() - self.health_received > self.timeout):
            return
        remaining = []
        for cloud in self.clouds:
            stamp = seconds(cloud.header.stamp)
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            if stamp <= self.last_stamp or not -0.1 <= age <= self.timeout:
                continue
            odom = min(self.odometry, key=lambda pose: abs(seconds(pose.header.stamp) - stamp))
            if abs(seconds(odom.header.stamp) - stamp) > self.tolerance:
                remaining.append(cloud)
                continue
            body = shifted_pose(odom, self.body_offset, self.body_rotation, 'base', cloud.header.stamp)
            sensor = shifted_pose(odom, self.lidar_offset, self.lidar_rotation, 'mid360', cloud.header.stamp)
            p = body.pose.pose.position
            position = (p.x, p.y, p.z)
            if self.last_body is not None:
                previous_time, previous_position = self.last_body
                dt = seconds(odom.header.stamp) - previous_time
                if dt <= 0:
                    continue
                raw = tuple((b-a)/dt for a, b in zip(previous_position, position))
                if dt > 1.0 or math.sqrt(sum(v*v for v in raw)) > 6.0:
                    self.on_relocalized(None)
                    break
                alpha = 1.0 - math.exp(-dt / 0.2)
                self.velocity = tuple((1-alpha)*a + alpha*b for a, b in zip(self.velocity, raw))
            self.last_body = (seconds(odom.header.stamp), position)
            body.twist.twist.linear.x, body.twist.twist.linear.y, body.twist.twist.linear.z = self.velocity
            output = copy.deepcopy(cloud)
            output.header.frame_id = 'world'
            self.body_pub.publish(body)
            self.sensor_pub.publish(sensor)
            self.cloud_pub.publish(output)
            transform = TransformStamped()
            transform.header, transform.child_frame_id = body.header, 'base'
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = position
            transform.transform.rotation = body.pose.pose.orientation
            self.base_tf.sendTransform(transform)
            self.last_pair, self.last_stamp = time.monotonic(), stamp
            self.pairs += 1
        self.clouds.clear()
        self.clouds.extend(remaining)

    def ready(self):
        health_ok = self.pose_source == 'tf' or (self.health == 'ok' and
                    time.monotonic() - self.health_received <= self.timeout)
        return (not self.inhibited and self.pairs >= 5 and health_ok and
                time.monotonic() - self.last_pair <= self.timeout)

    def on_goal(self, message):
        p = message.pose.position
        if (not self.ready() or message.header.frame_id not in ('world', self.source_frame) or
                not all(map(math.isfinite, (p.x, p.y, p.z)))):
            self.get_logger().warning('Goal rejected. Wait for READY and use the world frame')
            return
        output = copy.deepcopy(message)
        output.header.frame_id = 'world'
        output.header.stamp = self.get_clock().now().to_msg()
        self.goal_pub.publish(output)

    def publish_status(self):
        ready = self.ready()
        self.ready_pub.publish(Bool(data=ready))
        status = dict(state='READY' if ready else 'WAITING_FOR_SLAM', paired_frames=self.pairs,
                      pose_source=self.pose_source, inhibited=self.inhibited,
                      slam_health=self.health if self.pose_source == 'odometry' else 'unavailable_tf_only',
                      input_age_s=None if self.pairs == 0 else time.monotonic() - self.last_pair,
                      pair_tolerance_s=self.tolerance)
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    rclpy.init()
    node = PlanningInputBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
