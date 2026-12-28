#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('ma_nav')

    # 实车默认值；仿真入口或命令行已设置的参数优先。
    params_file_arg = DeclareLaunchArgument(
        'planner_params_path',
        default_value=os.path.join(pkg_share, 'config', 'planner.yaml'),
        description='Path to planner YAML config file'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (/clock) time instead of system/steady time'
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 visualization'
    )

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    ma_nav_node = Node(
        package='ma_nav',
        executable='ma_nav',
        name='ma_nav_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'planner_params_path': LaunchConfiguration('planner_params_path'),
            'use_sim_time': use_sim_time,
        }]
    )

    # 启动 RViz2 可视化
    rviz_config = os.path.join(pkg_share, 'config', 'nav.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        rviz_arg,
        ma_nav_node,
        rviz_node,
    ])
