import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_vfh = get_package_share_directory('mower_vfh_plus')
    pkg_mower_description = get_package_share_directory('mower_description')

    default_params = os.path.join(pkg_vfh, 'config', 'vfh_plus.yaml')
    mower_gazebo_launch = os.path.join(
        pkg_mower_description,
        'launch',
        'mower_gazebo.launch.py'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    mower_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mower_gazebo_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': gui,
            'rviz': rviz,
        }.items()
    )

    vfh_plus_node = Node(
        package='mower_vfh_plus',
        executable='vfh_plus_node',
        name='vfh_plus_node',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),

        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to VFH+ parameter file'
        ),

        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Whether to open Gazebo GUI'
        ),

        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Whether to open RViz2'
        ),

        mower_gazebo,

        # 等 Gazebo、机器人实体、雷达、差速插件初始化后再启动 VFH+
        TimerAction(
            period=6.0,
            actions=[vfh_plus_node]
        ),
    ])
