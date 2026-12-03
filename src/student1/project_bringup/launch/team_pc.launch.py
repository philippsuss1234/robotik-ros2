"""Start the normal pick-and-place flow with hardware by default."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from project_hardware.kinematics import DEFAULT_KINEMATICS_FILE


def validate_hardware_configuration(context):
    if LaunchConfiguration("use_hardware").perform(context) != "true":
        return []
    if not LaunchConfiguration("robot_ip").perform(context).strip():
        raise RuntimeError(
            "robot_ip is required when use_hardware:=true; "
            "set the UR5e controller address explicitly."
        )
    if not DEFAULT_KINEMATICS_FILE.is_file():
        raise RuntimeError(
            "Robot-specific UR5e calibration is missing at "
            f"{DEFAULT_KINEMATICS_FILE}. Extract it with "
            "`ros2 launch ur_calibration calibration_correction.launch.py "
            "robot_ip:=<UR5E_IP> "
            f"target_filename:={DEFAULT_KINEMATICS_FILE}`."
        )
    return []


def generate_launch_description():
    boolean_choices = ["true", "false", "1", "0"]
    model = PathJoinSubstitution([
        FindPackageShare("cube_detection"),
        "models",
        "cube_detector_best.pt",
    ])
    arguments = [
        DeclareLaunchArgument(
            "dashboard",
            default_value="false",
            choices=boolean_choices,
        ),
        DeclareLaunchArgument(
            "use_hardware",
            default_value="true",
            choices=["true", "false"],
            description=(
                "Use the physical UR5e for the normal pick-and-place cycle. "
                "Set false only for simulation and integration tests."
            ),
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="",
            description="UR5e controller address; required in hardware mode.",
        ),
        DeclareLaunchArgument(
            "detector",
            default_value="true",
            choices=boolean_choices,
            description="false only for externally supplied test detections",
        ),
        DeclareLaunchArgument("model_path", default_value=model),
        DeclareLaunchArgument("image_path", default_value=""),
        DeclareLaunchArgument("camera_index", default_value="0"),
        DeclareLaunchArgument(
            "show_image",
            default_value="false",
            choices=boolean_choices,
        ),
        DeclareLaunchArgument("confidence_threshold", default_value="0.70"),
        DeclareLaunchArgument("frame_period", default_value="0.2"),
        DeclareLaunchArgument("device", default_value="cpu"),
        DeclareLaunchArgument("object_timeout_sec", default_value="10.0"),
        DeclareLaunchArgument("workspace_x_min", default_value="-0.060"),
        DeclareLaunchArgument("workspace_x_max", default_value="0.265"),
        DeclareLaunchArgument("workspace_y_min", default_value="0.200"),
        DeclareLaunchArgument("workspace_y_max", default_value="0.660"),
        DeclareLaunchArgument("workspace_z_min", default_value="-0.095"),
        DeclareLaunchArgument("workspace_z_max", default_value="0.200"),
        DeclareLaunchArgument("work_surface_z", default_value="-0.095"),
        DeclareLaunchArgument("grasp_height", default_value="0.02"),
        DeclareLaunchArgument("marker_rgb_tolerance", default_value="20"),
        DeclareLaunchArgument("marker_min_area_px", default_value="25"),
    ]
    marker_points_mm = {
        "red": (-3.2, 631.0),
        "green": (170.9, 417.3),
        "blue": (76.3, 631.0),
        "turquoise": (115.21, 631.0),
        "yellow": (199.2, 631.0),
    }
    marker_rgb = {
        "red": (175, 75, 50),
        "green": (120, 150, 60),
        "blue": (65, 85, 150),
        "turquoise": (110, 190, 215),
        "yellow": (200, 200, 90),
    }
    for name, (x_mm, y_mm) in marker_points_mm.items():
        arguments.extend([
            DeclareLaunchArgument(f"marker_{name}_x_mm", default_value=str(x_mm)),
            DeclareLaunchArgument(f"marker_{name}_y_mm", default_value=str(y_mm)),
            DeclareLaunchArgument(
                f"marker_{name}_r",
                default_value=str(marker_rgb[name][0]),
            ),
            DeclareLaunchArgument(
                f"marker_{name}_g",
                default_value=str(marker_rgb[name][1]),
            ),
            DeclareLaunchArgument(
                f"marker_{name}_b",
                default_value=str(marker_rgb[name][2]),
            ),
        ])

    detector_arguments = {
        name: LaunchConfiguration(name)
        for name in (
            "model_path",
            "image_path",
            "camera_index",
            "show_image",
            "confidence_threshold",
            "frame_period",
            "device",
        )
    }
    calibration_parameters = {
        "calibration_mode": "markers",
        "robot_frame_id": "base_link",
        "workspace_x_min": ParameterValue(
            LaunchConfiguration("workspace_x_min"), value_type=float
        ),
        "workspace_x_max": ParameterValue(
            LaunchConfiguration("workspace_x_max"), value_type=float
        ),
        "workspace_y_min": ParameterValue(
            LaunchConfiguration("workspace_y_min"), value_type=float
        ),
        "workspace_y_max": ParameterValue(
            LaunchConfiguration("workspace_y_max"), value_type=float
        ),
        "workspace_z_min": ParameterValue(
            LaunchConfiguration("workspace_z_min"), value_type=float
        ),
        "workspace_z_max": ParameterValue(
            LaunchConfiguration("workspace_z_max"), value_type=float
        ),
        "work_surface_z": ParameterValue(
            LaunchConfiguration("work_surface_z"), value_type=float
        ),
        "grasp_height": ParameterValue(
            LaunchConfiguration("grasp_height"), value_type=float
        ),
        "marker_rgb_tolerance": ParameterValue(
            LaunchConfiguration("marker_rgb_tolerance"), value_type=int
        ),
        "marker_min_area_px": ParameterValue(
            LaunchConfiguration("marker_min_area_px"), value_type=int
        ),
    }
    for name in marker_points_mm:
        for coordinate in ("x_mm", "y_mm"):
            parameter = f"marker_{name}_{coordinate}"
            calibration_parameters[parameter] = ParameterValue(
                LaunchConfiguration(parameter), value_type=float
            )
        for channel in ("r", "g", "b"):
            parameter = f"marker_{name}_{channel}"
            calibration_parameters[parameter] = ParameterValue(
                LaunchConfiguration(parameter), value_type=int
            )

    shutdown = lambda reason: [EmitEvent(event=Shutdown(reason=reason))]
    common_system = GroupAction([
        PushRosNamespace("pc_demo"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("cube_detection"),
                "launch",
                "cube_detection.launch.py",
            ])),
            condition=IfCondition(LaunchConfiguration("detector")),
            launch_arguments=detector_arguments.items(),
        ),
        Node(
            package="project_motion",
            executable="calibration_node",
            output="screen",
            parameters=[calibration_parameters],
            on_exit=shutdown("Kalibrierung beendet"),
        ),
        Node(
            package="project_control",
            executable="state_machine",
            output="screen",
            parameters=[{
                "object_timeout_sec": ParameterValue(
                    LaunchConfiguration("object_timeout_sec"),
                    value_type=float,
                )
            }],
            on_exit=shutdown("Ablaufsteuerung beendet"),
        ),
        Node(
            package="project_control",
            executable="dashboard",
            output="screen",
            condition=IfCondition(LaunchConfiguration("dashboard")),
            on_exit=shutdown("Dashboard geschlossen"),
        ),
    ])
    mock_backend = GroupAction([
        PushRosNamespace("pc_demo"),
        Node(
            package="project_control",
            executable="mock_robot",
            output="screen",
            parameters=[{"enable_detection": False}],
            on_exit=shutdown("Bewegungssimulation beendet"),
        ),
    ], condition=UnlessCondition(LaunchConfiguration("use_hardware")))
    hardware_backend = GroupAction([
        Node(
            package="project_motion",
            executable="robot_motion",
            namespace="pc_demo",
            output="screen",
            parameters=[{
                "mock_mode": False,
                "robot_frame_id": "base_link",
            }],
            remappings=[
                ("motion/move_to_pose", "/hardware/motion/move_to_pose"),
                ("gripper/set_state", "/hardware/gripper/set_state"),
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("project_hardware"),
                "launch",
                "ur5e_hardware.launch.py",
            ])),
            launch_arguments={
                "enable_hardware": "true",
                "enable_motion": "true",
                "enable_gripper": "true",
                "safety_setup_confirmed": "true",
                "planning_scene_confirmed": "true",
                "robot_ip": LaunchConfiguration("robot_ip"),
            }.items(),
        ),
    ], condition=IfCondition(LaunchConfiguration("use_hardware")))

    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(function=validate_hardware_configuration),
            common_system,
            mock_backend,
            hardware_backend,
        ]
    )
