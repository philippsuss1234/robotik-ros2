from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path
import os


def generate_launch_description():
    model_path = os.path.expanduser(
        '~/robotik-ros2/src/student2/cube_detector_best.pt'
    )

    return LaunchDescription([
        Node(
            package='cube_detection',
            executable='detector',
            name='cube_detector',
            output='screen',
            parameters=[{
                'model_path': model_path,
                'camera_index': 0,
                'confidence_threshold': 0.70,
            }],
        ),
    ])
