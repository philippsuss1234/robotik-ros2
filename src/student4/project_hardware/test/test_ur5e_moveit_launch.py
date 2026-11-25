import importlib.util
from pathlib import Path

from launch import LaunchContext


LAUNCH_FILE = (
    Path(__file__).resolve().parents[1]
    / "launch"
    / "ur5e_moveit.launch.py"
)


def load_launch_module():
    spec = importlib.util.spec_from_file_location("ur5e_moveit_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_moveit_config_resolves_ur_type_before_deferred_start():
    context = LaunchContext()
    context.launch_configurations["ur_type"] = "ur5e"

    config = load_launch_module().build_moveit_config(context)

    assert isinstance(config.robot_description["robot_description"], str)
