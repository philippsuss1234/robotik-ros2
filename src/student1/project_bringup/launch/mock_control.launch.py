from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='project_control',
            executable='state_machine_node',
            name='state_machine_node',
            output='screen'
        ),

        Node(
            package='project_control',
            executable='dashboard_node',
            name='dashboard_node',
            output='screen'
        ),

    ])