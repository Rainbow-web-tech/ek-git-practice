"""方向 A 定位 + 自主导航入口。

前置：仿真已启动，且 maps/maze.yaml + maps/maze.pgm 已经建好。
  ros2 launch rc2027_exam student_lidar_nav.launch.py
  ros2 launch rc2027_exam student_lidar_nav.launch.py map:=$HOME/ws/maps/maze.yaml rviz:=false

组成：
  1) nav2_bringup/localization_launch.py  -> map_server + amcl（发布 map->exam_odom）
  2) student_lidar_pose                   -> /exam/localization/pose + /exam/localization/path
  3) student_lidar_mission                -> A* + 纯跟踪，发布 /exam/drive_controller/cmd_vel_unstamped
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rc2027_exam')
    nav2_share = get_package_share_directory('nav2_bringup')
    default_map = os.path.join(share, 'maps', 'maze.yaml')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': os.path.join(share, 'config', 'localization.yaml'),
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='自己建好的 maze.yaml 绝对路径'),
        DeclareLaunchArgument('pcd', default_value='',
                              description='3D 点云 maze.pcd 绝对路径，给了才发布 /exam/map_cloud'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(share, 'config', 'exam.rviz')),

        localization,

        Node(
            package='rc2027_exam',
            executable='student_lidar_pose',
            name='student_lidar_pose',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='rc2027_exam',
            executable='student_lidar_mission',
            name='student_lidar_mission',
            output='screen',
            parameters=[os.path.join(share, 'config', 'mission.yaml'),
                        {'use_sim_time': True}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='exam_rviz',
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': True}],
        ),
        # 只负责把 3D 地图挂到 /exam/map_cloud（接口表要求的方向 A 话题），
        # 2D 栅格仍由 nav2_map_server 提供，避免两个节点抢 /map。
        Node(
            package='rc2027_exam',
            executable='exam_map_viewer',
            name='exam_map_cloud_viewer',
            output='screen',
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('pcd'), "' != ''"])),
            parameters=[{
                'map_yaml': '',
                'pcd_file': LaunchConfiguration('pcd'),
                'frame_id': 'map',
                'use_sim_time': True,
            }],
        ),
    ])
