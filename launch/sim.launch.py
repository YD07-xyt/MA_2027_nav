#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_share = get_package_share_directory('ma_nav')

    # 先声明仿真默认值，再复用节点和 rviz 参数；命令行显式传参优先。
    return LaunchDescription([
        DeclareLaunchArgument(
            'planner_params_path',
            default_value=os.path.join(pkg_share, 'config', 'planner_sim.yaml'),
            description='Path to planner YAML config file',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time from /clock',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'real.launch.py'))
        ),
    ])
