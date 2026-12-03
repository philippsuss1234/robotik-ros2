"""Plan vision targets with MoveIt and mock hardware; never execute trajectories."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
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
                FindPackageShare("project_motion"),
                "launch",
                "ur5e_moveit_mock.launch.py",
            ])),
            launch_arguments={
                "launch_rviz": LaunchConfiguration("launch_rviz"),
            }.items(),
        ),
        Node(
            package="project_motion",
            executable="vision_motion_planner",
            namespace="pc_demo",
            output="screen",
            parameters=[{
                "allow_mock_targets": True,
                "place_position": [0.10, 0.60, 0.20],
                "place_orientation": [1.0, 0.0, 0.0, 0.0],
                "approach_offset_m": 0.001,
                "workspace_bounds": [-1.0, 1.0, -1.0, 1.0, -1.0, 2.0],
                "position_tolerance_m": 0.02,
                "orientation_tolerance_rad": 0.1,
                "planning_time_sec": 10.0,
                "home_joint_positions": [
                    0.0, -1.5707, 0.0, -1.5707, 0.0, 0.0,
                ],
            }],
        ),
    ])
