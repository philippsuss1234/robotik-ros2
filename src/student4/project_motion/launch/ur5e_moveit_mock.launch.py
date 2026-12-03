"""Start UR5e MoveIt planning with mock hardware only."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="false",
            choices=["true", "false", "1", "0"],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("ur_robot_driver"),
                "launch",
                "ur_control.launch.py",
            ])),
            launch_arguments={
                "ur_type": "ur5e",
                "robot_ip": "127.0.0.1",
                "use_mock_hardware": "true",
                "mock_sensor_commands": "true",
                "launch_rviz": "false",
                "launch_dashboard_client": "false",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("ur_moveit_config"),
                "launch",
                "ur_moveit.launch.py",
            ])),
            launch_arguments={
                "ur_type": "ur5e",
                "launch_rviz": LaunchConfiguration("launch_rviz"),
                "use_sim_time": "false",
            }.items(),
        ),
    ])
