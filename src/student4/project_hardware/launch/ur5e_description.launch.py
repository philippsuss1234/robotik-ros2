from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip'),
        DeclareLaunchArgument('ur_type', default_value='ur5e'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('ur_robot_driver'),
                'launch',
                'ur_rsp.launch.py',
            ])),
            launch_arguments={
                'robot_ip': LaunchConfiguration('robot_ip'),
                'ur_type': LaunchConfiguration('ur_type'),
                'description_file': PathJoinSubstitution([
                    FindPackageShare('project_hardware'),
                    'description',
                    'ur5e_robotiq_2f_85.urdf.xacro',
                ]),
            }.items(),
        ),
    ])
