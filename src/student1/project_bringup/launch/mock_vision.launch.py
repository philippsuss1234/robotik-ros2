from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='project_bringup',
            executable='camera_mock',
            name='camera_mock',
            output='screen'
        ),

        Node(
            package='project_vision',
            executable='vision_mock',
            name='vision_mock',
            output='screen'
        ),

        Node(
            package='project_motion',
            executable='calibration_node',
            name='calibration_node',
            parameters=[{'calibration_mode': 'mock'}],
            output='screen'
        ),

    ])
