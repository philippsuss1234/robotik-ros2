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
            namespace='mock',
            output='screen',
        ),
        Node(
            package='project_control',
            executable='mock_robot',
            namespace='mock',
            output='screen',
        ),
        Node(
            package='project_control',
            executable='dashboard',
            namespace='mock',
            output='screen',
            condition=IfCondition(LaunchConfiguration('dashboard')),
        ),
    ])