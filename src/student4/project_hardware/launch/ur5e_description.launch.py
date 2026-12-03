from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from project_hardware.kinematics import DEFAULT_KINEMATICS_FILE


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip'),
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        DeclareLaunchArgument(
            'kinematics_params_file',
            default_value=str(DEFAULT_KINEMATICS_FILE),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('ur_robot_driver'),
                'launch',
                'ur_rsp.launch.py',
            ])),
            launch_arguments={
                'robot_ip': LaunchConfiguration('robot_ip'),
                'ur_type': LaunchConfiguration('ur_type'),
                'kinematics_params_file': LaunchConfiguration(
                    'kinematics_params_file'
                ),
                'description_file': PathJoinSubstitution([
                    FindPackageShare('project_hardware'),
                    'description',
                    'ur5e_robotiq_2f_85.urdf.xacro',
                ]),
            }.items(),
        ),
    ])
