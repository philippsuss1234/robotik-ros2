from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ament_index_python.packages import (
    get_package_share_directory
)

import os


def generate_launch_description():

    bringup_dir = get_package_share_directory(
        'project_bringup'
    )

    vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_dir,
                'launch',
                'mock_vision.launch.py'
            )
        )
    )

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_dir,
                'launch',
                'mock_robot.launch.py'
            )
        )
    )

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_dir,
                'launch',
                'mock_control.launch.py'
            )
        )
    )

    return LaunchDescription([
        vision_launch,
        robot_launch,
        control_launch,
    ])