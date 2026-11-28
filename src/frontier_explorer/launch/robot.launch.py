"""
Real TurtleBot 4: SLAM + Nav2 + RViz (the explorer runs separately).

Run it on the PC (same ROS_DOMAIN_ID and RMW as the robot):
    ros2 launch frontier_explorer robot.launch.py
    ros2 launch frontier_explorer robot.launch.py rviz:=false

Then, in a second terminal (it waits for Nav2 by itself, press D to undock and start):
    ros2 run frontier_explorer explorer_node

The robot base, LiDAR and /dock_status come from the robot itself (turtlebot4 bringup
runs on the Raspberry Pi), so nothing is spawned here and use_sim_time is false.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# see sim_stack.launch.py: works with --symlink-install, otherwise pass rviz_config:=
WS_DIR = Path(os.path.realpath(__file__)).parents[3]


def generate_launch_description():
    pkg_tb4_nav = get_package_share_directory('turtlebot4_navigation')

    args = [
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(WS_DIR / 'gazibo_env' / 'turtlebot4_slam_nav.rviz')),
    ]

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_tb4_nav, 'launch', 'slam.launch.py')),
        launch_arguments=[('use_sim_time', 'false')])
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_tb4_nav, 'launch', 'nav2.launch.py')),
        launch_arguments=[('use_sim_time', 'false')])

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': False}], output='log',
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [slam, nav2, rviz])
