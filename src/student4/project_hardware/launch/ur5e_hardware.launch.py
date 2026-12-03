"""Isolated UR5e bringup; connection and movement are disabled by default."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from project_hardware.kinematics import DEFAULT_KINEMATICS_FILE


def launch_components(context):
    hardware_enabled = LaunchConfiguration("enable_hardware").perform(context) == "true"
    gripper_enabled = LaunchConfiguration("enable_gripper").perform(context) == "true"
    robot_ip = LaunchConfiguration("robot_ip").perform(context).strip()
    if hardware_enabled and not robot_ip:
        raise RuntimeError(
            "robot_ip is required when enable_hardware:=true; "
            "set the UR5e controller address explicitly."
        )
    if hardware_enabled and not DEFAULT_KINEMATICS_FILE.is_file():
        raise RuntimeError(
            "Robot-specific UR5e calibration is missing at "
            f"{DEFAULT_KINEMATICS_FILE}."
        )
    if gripper_enabled and not hardware_enabled:
        raise RuntimeError(
            "enable_hardware:=true is required when enable_gripper:=true."
        )

    actions = []
    if hardware_enabled:
        actions.extend([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare("ur_robot_driver"),
                    "launch",
                    "ur_control.launch.py",
                ])),
                launch_arguments={
                    "ur_type": "ur5e",
                    "robot_ip": robot_ip,
                    "use_mock_hardware": "false",
                    "launch_rviz": "false",
                    "launch_dashboard_client": "false",
                    "description_launchfile": PathJoinSubstitution([
                        FindPackageShare("project_hardware"),
                        "launch",
                        "ur5e_description.launch.py",
                    ]),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare("project_hardware"),
                    "launch",
                    "ur5e_moveit.launch.py",
                ])),
                launch_arguments={
                    "ur_type": "ur5e",
                    "launch_rviz": LaunchConfiguration("launch_rviz"),
                    "use_sim_time": "false",
                }.items(),
            ),
        ])
    if gripper_enabled:
        actions.append(
            Node(
                package="project_hardware",
                executable="robotiq_2f85_urcap_server",
                namespace="hardware",
                output="screen",
                parameters=[{
                    "hardware_enabled": True,
                    "gripper_enabled": True,
                    "robot_ip": robot_ip,
                }],
                remappings=[
                    ("gripper/set_state", LaunchConfiguration("gripper_action_name")),
                ],
            )
        )

    actions.append(
        Node(
            package="project_hardware",
            executable="ur5e_motion_server",
            namespace="hardware",
            output="screen",
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare("project_hardware"),
                    "config",
                    "ur5e_safety.yaml",
                ]),
                {
                    "hardware_enabled": ParameterValue(
                        LaunchConfiguration("enable_hardware"),
                        value_type=bool,
                    ),
                    "motion_enabled": ParameterValue(
                        LaunchConfiguration("enable_motion"),
                        value_type=bool,
                    ),
                    "safety_setup_confirmed": ParameterValue(
                        LaunchConfiguration("safety_setup_confirmed"),
                        value_type=bool,
                    ),
                    "planning_scene_confirmed": ParameterValue(
                        LaunchConfiguration("planning_scene_confirmed"),
                        value_type=bool,
                    ),
                },
            ],
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "enable_hardware",
            default_value="true",
            choices=["true", "false"],
            description="Start the real UR driver and MoveIt stack.",
        ),
        DeclareLaunchArgument(
            "enable_gripper",
            default_value="false",
            choices=["true", "false"],
            description="Start the Robotiq 2F-85 URCap action server.",
        ),
        DeclareLaunchArgument(
            "gripper_action_name",
            default_value="gripper/set_state",
            description=(
                "Action name for the physical gripper. Relative names resolve "
                "inside /hardware; absolute names can target another namespace."
            ),
        ),
        DeclareLaunchArgument(
            "enable_motion",
            default_value="true",
            choices=["true", "false"],
            description="Permit MoveToPose goals after measured safety setup.",
        ),
        DeclareLaunchArgument(
            "safety_setup_confirmed",
            default_value="true",
            choices=["true", "false"],
            description="Explicit acknowledgment that cell-specific safety setup is complete.",
        ),
        DeclareLaunchArgument(
            "planning_scene_confirmed",
            default_value="true",
            choices=["true", "false"],
            description="Collision geometry was checked and confirmed on the real setup.",
        ),
        DeclareLaunchArgument("robot_ip", default_value=""),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="false",
            choices=["true", "false"],
        ),
        OpaqueFunction(function=launch_components),
    ])
