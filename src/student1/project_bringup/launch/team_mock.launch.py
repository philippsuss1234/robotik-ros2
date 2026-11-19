from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = 'mock_v1'
    return LaunchDescription([
        # Validate before starting nodes: malformed input must not leave orphan processes.
        DeclareLaunchArgument(
            'dashboard', default_value='false', choices=['true', 'false', '1', '0']),
        Node(package='project_bringup', executable='camera_mock', namespace=namespace),
        Node(package='project_vision', executable='vision_mock', namespace=namespace),
        Node(package='project_motion', executable='calibration_node', namespace=namespace,
             parameters=[{
                 'calibration_mode': 'mock',
                 'workspace_x_min': -1.0, 'workspace_x_max': 1.0,
                 'workspace_y_min': -1.0, 'workspace_y_max': 1.0,
                 'workspace_z_min': -1.0, 'workspace_z_max': 1.0,
             }]),
        Node(package='project_motion', executable='actuators_mock', namespace=namespace),
        Node(package='project_bringup', executable='control_mock_bridge', namespace=namespace),
        Node(package='project_motion', executable='robot_motion', namespace=namespace,
             parameters=[{
                 'workspace_x_min': -1.0, 'workspace_x_max': 1.0,
                 'workspace_y_min': -1.0, 'workspace_y_max': 1.0,
                 'workspace_z_min': -1.0, 'workspace_z_max': 1.0,
             }]),
        Node(package='project_control', executable='state_machine', namespace=namespace),
        Node(package='project_control', executable='dashboard', namespace=namespace,
             condition=IfCondition(LaunchConfiguration('dashboard'))),
    ])
