from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    ur_type = LaunchConfiguration('ur_type')
    share_dir = Path(get_package_share_directory('project_hardware'))
    description_file = share_dir / 'description' / 'ur5e_robotiq_2f_85.urdf.xacro'
    semantic_file = share_dir / 'description' / 'ur5e_robotiq_2f_85.srdf'
    moveit_config = (
        MoveItConfigsBuilder(robot_name='ur', package_name='ur_moveit_config')
        .robot_description(
            file_path=description_file,
            mappings={'name': ur_type, 'ur_type': ur_type},
        )
        .robot_description_semantic(file_path=semantic_file)
        .to_moveit_configs()
    )

    rviz_config = (
        Path(get_package_share_directory('ur_moveit_config'))
        / 'config'
        / 'moveit.rviz'
    )
    wait_robot_description = Node(
        package='ur_robot_driver',
        executable='wait_for_robot_description',
        output='screen',
    )
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )
    rviz = Node(
        package='rviz2',
        condition=IfCondition(LaunchConfiguration('launch_rviz')),
        executable='rviz2',
        name='rviz2_moveit',
        output='log',
        arguments=['-d', str(rviz_config)],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur5e', choices=['ur5e']),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_robot_description,
                on_exit=[move_group, rviz],
            )
        ),
        wait_robot_description,
    ])
