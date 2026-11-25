import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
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
    context.launch_configurations.update({
        "ur_type": "ur5e",
        "kinematics_params_file": str(
            Path(get_package_share_directory("ur_description"))
            / "config"
            / "ur5e"
            / "default_kinematics.yaml"
        ),
    })

    config = load_launch_module().build_moveit_config(context)

    assert isinstance(config.robot_description["robot_description"], str)


def test_moveit_use_sim_time_is_a_boolean_parameter():
    context = LaunchContext()
    context.launch_configurations.update({
        "ur_type": "ur5e",
        "kinematics_params_file": str(
            Path(get_package_share_directory("ur_description"))
            / "config"
            / "ur5e"
            / "default_kinematics.yaml"
        ),
        "launch_rviz": "false",
        "use_sim_time": "false",
    })

    move_group, _ = load_launch_module().build_moveit_nodes(context)

    use_sim_time_parameters = move_group._Node__parameters[-1]
    parameter_names = {
        name[0].text: value for name, value in use_sim_time_parameters.items()
    }

    assert parameter_names == {"use_sim_time": False}
