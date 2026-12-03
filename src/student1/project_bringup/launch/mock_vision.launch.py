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
            parameters=[{
                'calibration_mode': 'mock',
                'workspace_x_min': -1.0, 'workspace_x_max': 1.0,
                'workspace_y_min': -1.0, 'workspace_y_max': 1.0,
                'workspace_z_min': -1.0, 'workspace_z_max': 1.0,
            }],
            output='screen'
        ),

    ])
