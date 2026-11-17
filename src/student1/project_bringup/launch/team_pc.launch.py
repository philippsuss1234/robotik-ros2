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
             on_exit=shutdown("Kalibrierung beendet")),
        Node(package="project_control", executable="state_machine", output="screen",
             parameters=[{"object_timeout_sec": ParameterValue(LaunchConfiguration("object_timeout_sec"), value_type=float)}],
             on_exit=shutdown("Ablaufsteuerung beendet")),
        Node(package="project_control", executable="dashboard", output="screen",
             condition=IfCondition(LaunchConfiguration("dashboard")),
             on_exit=shutdown("Dashboard geschlossen")),
    ])])
