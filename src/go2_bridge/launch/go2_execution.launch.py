"""Attach a paused trajectory follower and dry-run executor to planning preview."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('go2_bridge'), 'config', 'go2_execution.yaml')
    controller = Node(package='go2_bridge', executable='go2_trajectory_controller',
                      name='closed_loop_controller', output='screen', parameters=[config],
                      remappings=[('body_pose', '/LIO/odom_vehicle')])
    bridge = Node(package='go2_bridge', executable='go2_cmd_vel_bridge_node',
                  name='go2_cmd_vel_bridge_node', output='screen', parameters=[config, {
                      'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                      'motion_lock_path': LaunchConfiguration('motion_lock_path'),
                      'network_interface': LaunchConfiguration('network_interface')}])
    return LaunchDescription([
        DeclareLaunchArgument('ros_domain_id', default_value=os.environ.get('ROS_DOMAIN_ID', '10')),
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('network_interface', default_value='enP8p1s0'),
        DeclareLaunchArgument('motion_lock_path', default_value='/tmp/go2_motion.lock'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
        RegisterEventHandler(OnProcessExit(target_action=controller,
            on_exit=[EmitEvent(event=Shutdown(reason='Trajectory follower exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=bridge,
            on_exit=[EmitEvent(event=Shutdown(reason='Go2 executor exited'))])),
        controller, bridge,
    ])
