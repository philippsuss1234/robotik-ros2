from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
        ),
    ])