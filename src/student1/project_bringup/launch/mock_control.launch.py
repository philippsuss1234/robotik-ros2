from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'dashboard', default_value='false', choices=['true', 'false', '1', '0']),

        Node(
            package='project_control',
            executable='state_machine',
            name='state_machine_node',
            output='screen'
        ),

        Node(
            package='project_control',
            executable='dashboard',
            name='dashboard_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('dashboard')),
        ),

        Node(
            package='project_motion',
            executable='robot_motion',
            name='robot_motion_node',
            parameters=[{
                'workspace_x_min': -1.0, 'workspace_x_max': 1.0,
                'workspace_y_min': -1.0, 'workspace_y_max': 1.0,
                'workspace_z_min': -1.0, 'workspace_z_max': 1.0,
            }],
            output='screen'
        ),

    ])