"""Real/file detection and existing FSM, with simulated motion and gripper only."""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    boolean_choices = ["true", "false", "1", "0"]
    model = PathJoinSubstitution([FindPackageShare("cube_detection"), "models", "cube_detector_best.pt"])
    arguments = [
        DeclareLaunchArgument("dashboard", default_value="false", choices=boolean_choices),
        DeclareLaunchArgument("detector", default_value="true", choices=boolean_choices,
                              description="false only for externally supplied test detections"),
        DeclareLaunchArgument("model_path", default_value=model),
        DeclareLaunchArgument("image_path", default_value=""),
        DeclareLaunchArgument("camera_index", default_value="0"),
        DeclareLaunchArgument("show_image", default_value="false", choices=boolean_choices),
        DeclareLaunchArgument("confidence_threshold", default_value="0.70"),
        DeclareLaunchArgument("frame_period", default_value="0.2"),
        DeclareLaunchArgument("device", default_value="cpu"),
        DeclareLaunchArgument("object_timeout_sec", default_value="10.0"),
        DeclareLaunchArgument("workspace_x_min", default_value="-0.040"),
        DeclareLaunchArgument("workspace_x_max", default_value="0.265"),
        DeclareLaunchArgument("workspace_y_min", default_value="0.200"),
        DeclareLaunchArgument("workspace_y_max", default_value="0.660"),
        DeclareLaunchArgument("workspace_z_min", default_value="-0.095"),
        DeclareLaunchArgument("workspace_z_max", default_value="0.200"),
        DeclareLaunchArgument("work_surface_z", default_value="-0.095"),
        DeclareLaunchArgument("marker_green_x", default_value="-0.03969"),
        DeclareLaunchArgument("marker_green_y", default_value="0.62510"),
        DeclareLaunchArgument("marker_pink_x", default_value="0.10741"),
        DeclareLaunchArgument("marker_pink_y", default_value="0.52075"),
        DeclareLaunchArgument("marker_red_x", default_value="-0.03770"),
        DeclareLaunchArgument("marker_red_y", default_value="0.41643"),
        DeclareLaunchArgument("marker_lila_x", default_value="0.25618"),
        DeclareLaunchArgument("marker_lila_y", default_value="0.41778"),
        DeclareLaunchArgument("grasp_height", default_value="0.02"),
        DeclareLaunchArgument("marker_green_hue", default_value="60"),
        DeclareLaunchArgument("marker_pink_hue", default_value="165"),
        DeclareLaunchArgument("marker_red_hue", default_value="0"),
        DeclareLaunchArgument("marker_lila_hue", default_value="130"),
        DeclareLaunchArgument("marker_hue_tolerance", default_value="6"),
        DeclareLaunchArgument("marker_min_saturation", default_value="70"),
        DeclareLaunchArgument("marker_min_value", default_value="40"),
        DeclareLaunchArgument("marker_min_area_px", default_value="25"),
    ]
    detector_arguments = {name: LaunchConfiguration(name) for name in (
        "model_path", "image_path", "camera_index", "show_image",
        "confidence_threshold", "frame_period", "device")}
    shutdown = lambda reason: [EmitEvent(event=Shutdown(reason=reason))]
    return LaunchDescription(arguments + [GroupAction([
        PushRosNamespace("pc_demo"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("cube_detection"), "launch", "cube_detection.launch.py"])),
            condition=IfCondition(LaunchConfiguration("detector")),
            launch_arguments=detector_arguments.items()),
        Node(package="project_control", executable="mock_robot", output="screen",
             parameters=[{"enable_detection": False}],
             on_exit=shutdown("Bewegungssimulation beendet")),
        Node(package="project_motion", executable="calibration_node", output="screen",
             parameters=[{
                 "robot_frame_id": "base_link",
                 "workspace_x_min": ParameterValue(LaunchConfiguration("workspace_x_min"), value_type=float),
                 "workspace_x_max": ParameterValue(LaunchConfiguration("workspace_x_max"), value_type=float),
                 "workspace_y_min": ParameterValue(LaunchConfiguration("workspace_y_min"), value_type=float),
                 "workspace_y_max": ParameterValue(LaunchConfiguration("workspace_y_max"), value_type=float),
                 "workspace_z_min": ParameterValue(LaunchConfiguration("workspace_z_min"), value_type=float),
                 "workspace_z_max": ParameterValue(LaunchConfiguration("workspace_z_max"), value_type=float),
                 "work_surface_z": ParameterValue(LaunchConfiguration("work_surface_z"), value_type=float),
                 "grasp_height": ParameterValue(LaunchConfiguration("grasp_height"), value_type=float),
                 "marker_green_x": ParameterValue(LaunchConfiguration("marker_green_x"), value_type=float),
                 "marker_green_y": ParameterValue(LaunchConfiguration("marker_green_y"), value_type=float),
                 "marker_pink_x": ParameterValue(LaunchConfiguration("marker_pink_x"), value_type=float),
                 "marker_pink_y": ParameterValue(LaunchConfiguration("marker_pink_y"), value_type=float),
                 "marker_red_x": ParameterValue(LaunchConfiguration("marker_red_x"), value_type=float),
                 "marker_red_y": ParameterValue(LaunchConfiguration("marker_red_y"), value_type=float),
                 "marker_lila_x": ParameterValue(LaunchConfiguration("marker_lila_x"), value_type=float),
                 "marker_lila_y": ParameterValue(LaunchConfiguration("marker_lila_y"), value_type=float),
                 "marker_green_hue": ParameterValue(LaunchConfiguration("marker_green_hue"), value_type=int),
                 "marker_pink_hue": ParameterValue(LaunchConfiguration("marker_pink_hue"), value_type=int),
                 "marker_red_hue": ParameterValue(LaunchConfiguration("marker_red_hue"), value_type=int),
                 "marker_lila_hue": ParameterValue(LaunchConfiguration("marker_lila_hue"), value_type=int),
                 "marker_hue_tolerance": ParameterValue(LaunchConfiguration("marker_hue_tolerance"), value_type=int),
                 "marker_min_saturation": ParameterValue(LaunchConfiguration("marker_min_saturation"), value_type=int),
                 "marker_min_value": ParameterValue(LaunchConfiguration("marker_min_value"), value_type=int),
                 "marker_min_area_px": ParameterValue(LaunchConfiguration("marker_min_area_px"), value_type=int),
             }],
             on_exit=shutdown("Kalibrierung beendet")),
        Node(package="project_control", executable="state_machine", output="screen",
             parameters=[{"object_timeout_sec": ParameterValue(LaunchConfiguration("object_timeout_sec"), value_type=float)}],
             on_exit=shutdown("Ablaufsteuerung beendet")),
        Node(package="project_control", executable="dashboard", output="screen",
             condition=IfCondition(LaunchConfiguration("dashboard")),
             on_exit=shutdown("Dashboard geschlossen")),
    ])])
