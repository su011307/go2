"""Validated sensor input and planning preview for Go2."""
import os
import shutil

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return value(name).lower() in ('1', 'true', 'yes', 'on')

    own = get_package_share_directory('go2_bridge')
    scan = get_package_share_directory('scan_planner')
    start_slam = flag('start_slam')
    use_driver = flag('use_livox_driver')
    pose_source = value('pose_source')
    if pose_source not in ('tf', 'odometry'):
        raise ValueError('pose_source must be tf or odometry')
    if start_slam and pose_source != 'tf':
        raise ValueError('The bundled SLAM exposes TF. Use pose_source:=tf when start_slam:=true')
    if use_driver and not start_slam:
        raise ValueError('use_livox_driver requires start_slam:=true')
    navi_mode = int(value('navi_mode'))
    if navi_mode not in (1, 2, 3):
        raise ValueError('navi_mode must be 1, 2 or 3')
    nodes = []
    if start_slam:
        config_path = value('voxelslam_config')
        with open(config_path, encoding='utf-8') as stream:
            slam = yaml.safe_load(stream)['/**']['ros__parameters']
        general = slam['General']
        stride = int(general.get('point_filter_num', 3))
        if stride < 1:
            raise ValueError('General.point_filter_num must be positive')
        if use_driver:
            xfer_format = int(value('xfer_format'))
            if xfer_format != 1:
                raise ValueError('This Go2 profile uses Livox CustomMsg. Set xfer_format:=1')
            livox = get_package_share_directory('livox_ros_driver2')
            driver_config = value('livox_config') or os.path.join(livox, 'config', 'MID360_config.json')
            nodes.append(Node(
                package='livox_ros_driver2', executable='livox_ros_driver2_node',
                name='livox_lidar_publisher', output='screen', parameters=[{
                    'xfer_format': xfer_format, 'multi_topic': 0, 'data_src': 0,
                    'publish_freq': 10.0, 'output_data_type': 0, 'frame_id': 'livox_frame',
                    'lvx_file_path': '', 'user_config_path': driver_config,
                    'cmdline_input_bd_code': 'livox0000000001'}],
                remappings=[('livox/lidar', value('lidar_topic')), ('livox/imu', value('imu_topic'))]))
        nodes.append(Node(
            package='go2_bridge', executable='sensor_input_bridge_node', output='screen',
            parameters=[{'point_stride': stride, 'blind_squared': float(general.get('blind', 0.5))}],
            remappings=[('lidar', value('lidar_topic')), ('imu', value('imu_topic')),
                        ('validated/lidar', '/go2/validated/lidar'),
                        ('validated/imu', '/go2/validated/imu')]))
        nodes.append(Node(
            package='voxel_slam', executable='voxelslam', name='voxelslam', output='screen',
            parameters=[config_path, {
                'General.lid_topic': '/go2/validated/lidar', 'General.imu_topic': '/go2/validated/imu',
                'General.lidar_type': 0, 'General.point_filter_num': 1,
                'General.save_path': '/tmp/', 'General.bagname': 'go2_voxel',
                'General.previous_map': '', 'General.is_save_map': 0,
                'General.imu_acc_unit_is_g': flag('imu_acc_unit_is_g'), 'finish': False}]))

    with open(os.path.join(scan, 'config', 'planner.yaml'), encoding='utf-8') as stream:
        planner_parameters = yaml.safe_load(stream)['scan_planner_node']['ros__parameters']
    with open(os.path.join(own, 'config', 'go2_planner.yaml'), encoding='utf-8') as stream:
        profile = yaml.safe_load(stream)
    adapter_parameters = profile['planning_input_bridge']['ros__parameters']
    if start_slam:
        adapter_parameters['imu_to_lidar_xyz'] = general['extrinsic_tran']
        # The MID360 profile uses identity IMU-to-LiDAR rotation. Other mounts
        # must provide the matching quaternion explicitly in go2_planner.yaml.
        if general['extrinsic_rota'] != [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]:
            raise ValueError('This MID360 profile requires identity General.extrinsic_rota')
    adapter_parameters.update(pose_source=pose_source, source_frame=value('source_frame'))
    nodes.extend([
        Node(package='go2_bridge', executable='planning_input_bridge.py', output='screen',
             parameters=[adapter_parameters], remappings=[
                 ('slam_cloud', value('slam_cloud_topic')), ('slam_odometry', value('slam_odom_topic')),
                 ('slam_health', value('slam_health_topic')), ('body_pose', '/LIO/odom_vehicle'),
                 ('sensor_pose', '/LIO/odom_imu'), ('cloud', '/go2/planning/cloud'),
                 ('goal', '/move_base_simple/goal'), ('planner_goal', '/go2/planning/goal')]),
        Node(package='scan_planner', executable='scan_planner_node', name='scan_planner_node',
             output='screen', parameters=[planner_parameters,
                 profile['scan_planner_node']['ros__parameters'], {'fsm.navi_mode': navi_mode}],
             remappings=[('body_pose', '/LIO/odom_vehicle'), ('sensor_pose', '/LIO/odom_imu'),
                         ('cloud', '/go2/planning/cloud'),
                         ('move_base_simple/goal', '/go2/planning/goal')]),
    ])
    if flag('enable_model'):
        if shutil.which('xacro') is None:
            raise RuntimeError('enable_model requires ros-<distro>-xacro. Install it or set enable_model:=false')
        go2 = get_package_share_directory('go2_description')
        nodes.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='go2_robot_state_publisher', output='screen', parameters=[{
                'robot_description': ParameterValue(Command([
                    'xacro ', os.path.join(go2, 'xacro', 'robot.xacro'), ' use_gazebo:=false']), value_type=str)}]))
    if flag('enable_rviz'):
        nodes.append(Node(package='rviz2', executable='rviz2', output='screen',
                          arguments=['-d', os.path.join(own, 'rviz', 'go2_planning.rviz')]))
    return nodes


def generate_launch_description():
    own = get_package_share_directory('go2_bridge')
    defaults = {
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '10'),
        'lidar_topic': '/livox/lidar', 'imu_topic': '/livox/imu',
        'imu_acc_unit_is_g': 'true', 'use_livox_driver': 'true',
        'xfer_format': '1', 'livox_config': '', 'start_slam': 'true',
        'voxelslam_config': os.path.join(own, 'config', 'voxel_slam.yaml'),
        'pose_source': 'tf', 'source_frame': 'camera_init', 'slam_cloud_topic': '/map_scan',
        'slam_odom_topic': '/slam/odometry', 'slam_health_topic': '/slam_degenerate',
        'navi_mode': '1', 'enable_model': 'false', 'enable_rviz': 'false',
    }
    arguments = [DeclareLaunchArgument(name, default_value=default) for name, default in defaults.items()]
    return LaunchDescription(arguments + [
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
        OpaqueFunction(function=_setup)])
