"""Calibrated single-cube position test; gripper and motion gates stay off by default."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    boolean_choices = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument(
            'enable_hardware',
            default_value='false',
            choices=boolean_choices,
            description='Start the real UR driver and MoveIt.',
        ),
        DeclareLaunchArgument(
            'enable_motion',
            default_value='false',
            choices=boolean_choices,
            description='Unlock the hardware MoveToPose action server.',
        ),
        DeclareLaunchArgument(
            'safety_setup_confirmed',
            default_value='false',
            choices=boolean_choices,
        ),
        DeclareLaunchArgument(
            'planning_scene_confirmed',
            default_value='true',
            choices=boolean_choices,
            description='Collision geometry was checked and confirmed on the real setup.',
        ),
        DeclareLaunchArgument(
            'enable_gripper',
            default_value='false',
            choices=['false'],
            description='The cube position test never starts the gripper server.',
        ),
        DeclareLaunchArgument(
            'launch_dashboard',
            default_value='true',
            choices=boolean_choices,
            description='Start the GUI dashboard for the manual single-move request.',
        ),
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='false',
            choices=boolean_choices,
        ),
        DeclareLaunchArgument('approach_clearance_m', default_value='0.10'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cube_detection'),
                'launch',
                'cube_detection.launch.py',
            ])),
            launch_arguments={
                'camera_index': LaunchConfiguration('camera_index'),
            }.items(),
        ),
        Node(
            package='project_motion',
            executable='calibration_node',
            output='screen',
            parameters=[{
                'calibration_mode': 'markers',
                'robot_frame_id': 'base_link',
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('project_hardware'),
                'launch',
                'ur5e_hardware.launch.py',
            ])),
            launch_arguments={
                'enable_hardware': LaunchConfiguration('enable_hardware'),
                'enable_gripper': LaunchConfiguration('enable_gripper'),
                'enable_motion': LaunchConfiguration('enable_motion'),
                'safety_setup_confirmed': LaunchConfiguration(
                    'safety_setup_confirmed'
                ),
                'planning_scene_confirmed': LaunchConfiguration(
                    'planning_scene_confirmed'
                ),
                'robot_ip': LaunchConfiguration('robot_ip'),
                'launch_rviz': LaunchConfiguration('launch_rviz'),
            }.items(),
        ),
        Node(
            package='project_motion',
            executable='cube_position_test',
            output='screen',
            parameters=[{
                'robot_frame_id': 'base_link',
                'approach_clearance_m': ParameterValue(
                    LaunchConfiguration('approach_clearance_m'),
                    value_type=float,
                ),
            }],
        ),
        Node(
            package='project_control',
            executable='dashboard',
            output='screen',
            parameters=[{'single_test_mode': True}],
            condition=IfCondition(LaunchConfiguration('launch_dashboard')),
        ),
    ])
