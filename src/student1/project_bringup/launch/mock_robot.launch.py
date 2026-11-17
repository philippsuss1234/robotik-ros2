from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='project_motion',
            executable='actuators_mock',
            name='actuators_mock',
            output='screen'
        ),

        Node(
            package='project_bringup',
            executable='control_mock_bridge',
            name='control_mock_bridge',
            output='screen'
        ),

    ])
