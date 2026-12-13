"""方向 A 建图入口：slam_toolbox 在线异步建图（可选同时累积 3D 点云到 pcd）。

仿真必须单独启动：
  ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=student \
       lidar_type:=gpu gui:=true rviz:=true

然后：
  ros2 launch rc2027_exam student_lidar_slam.launch.py
  ros2 launch rc2027_exam student_lidar_slam.launch.py pcd:=true \
       pcd_output:=$HOME/ws/maps/maze.pcd

建图跑完（3 处死胡同都进过）分两步存图：
  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
       "{name: {data: $HOME/ws/maps/maze}}"
  ros2 service call /student_lidar_pcd_mapper/save std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rc2027_exam')
    params = os.path.join(share, 'config', 'slam_toolbox.yaml')
    use_pcd = LaunchConfiguration('pcd')

    return LaunchDescription([
        DeclareLaunchArgument('pcd', default_value='false', choices=['true', 'false'],
                              description='是否同时累积 3D 点云并保存 maze.pcd'),
        DeclareLaunchArgument('pcd_output', default_value='maze.pcd'),
        DeclareLaunchArgument('voxel_size', default_value='0.05'),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params, {'use_sim_time': True}],
        ),
        Node(
            package='rc2027_exam',
            executable='student_lidar_pcd_mapper',
            name='student_lidar_pcd_mapper',
            output='screen',
            condition=IfCondition(use_pcd),
            parameters=[{
                'use_sim_time': True,
                'output': LaunchConfiguration('pcd_output'),
                'voxel_size': LaunchConfiguration('voxel_size'),
            }],
        ),
    ])
