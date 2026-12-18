"""Cartographer 2D 建图启动文件（对照实验用，不影响 slam_toolbox 主线）。

启动内容：
  1. cartographer_node       —— 真正建图的节点，加载 config/maze_2d.lua
  2. occupancy_grid_node     —— 把子图转成 nav_msgs/OccupancyGrid 发到 /map 供 RViz 显示

用法：
  ros2 launch rc2027_exam student_carto_slam.launch.py
  ros2 launch rc2027_exam student_carto_slam.launch.py map_resolution:=0.05 publish_period:=1.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rc2027_exam')
    config_dir = os.path.join(share, 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')
    resolution = LaunchConfiguration('map_resolution')
    period = LaunchConfiguration('publish_period')

    declare = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_resolution', default_value='0.05'),
        DeclareLaunchArgument('publish_period', default_value='1.0'),
        DeclareLaunchArgument('configuration_basename', default_value='maze_2d.lua'),
    ]

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', config_dir,
            '-configuration_basename', LaunchConfiguration('configuration_basename'),
        ],
        remappings=[
            ('scan', '/exam/scan'),
            ('odom', '/exam/drive_controller/odom'),
        ],
    )

    # 注意：可执行文件名是 cartographer_occupancy_grid_node（不是 occupancy_grid_node），
    # 且 resolution / publish_period_sec 是 ROS 参数，不是 -xxx 命令行选项。
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'resolution': resolution},
            {'publish_period_sec': period},
        ],
    )

    return LaunchDescription(declare + [cartographer_node, occupancy_grid_node])
