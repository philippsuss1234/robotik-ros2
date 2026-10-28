from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def detector(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    model = Path(value("model_path")).expanduser()
    image = value("image_path")
    if not model.is_file():
        raise RuntimeError(f"YOLO-Modell nicht gefunden: {model}")
    if image and not Path(image).expanduser().is_file():
        raise RuntimeError(f"Bilddatei nicht gefunden: {image}")
    return [Node(
        package="cube_detection", executable="detector", output="screen",
        parameters=[{
            "model_path": str(model), "image_path": image,
            "camera_index": int(value("camera_index")),
            "confidence_threshold": float(value("confidence_threshold")),
            "show_image": value("show_image") in ("true", "1"),
            "frame_period": float(value("frame_period")), "device": value("device"),
        }],
        on_exit=[EmitEvent(event=Shutdown(reason="Erkennungsprozess beendet"))],
    )]


def generate_launch_description():
    model = PathJoinSubstitution([FindPackageShare("cube_detection"), "models", "cube_detector_best.pt"])
    return LaunchDescription([
        DeclareLaunchArgument("model_path", default_value=model),
        DeclareLaunchArgument("image_path", default_value=""),
        DeclareLaunchArgument("camera_index", default_value="0"),
        DeclareLaunchArgument("confidence_threshold", default_value="0.70"),
        DeclareLaunchArgument("show_image", default_value="false",
                              choices=["true", "false", "1", "0"]),
        DeclareLaunchArgument("frame_period", default_value="0.2"),
        DeclareLaunchArgument("device", default_value="cpu"),
        OpaqueFunction(function=detector),
    ])
