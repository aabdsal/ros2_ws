"""Práctica 2.3: mapeo con slam_toolbox + go_to_pose leyendo la pose de TF map -> base_link.

  ros2 launch clase_slam control_en_mapa.launch.py
  # En RViz, herramienta «2D Goal Pose» (Fixed Frame = map) para mandar objetivos.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    slam_share = get_package_share_directory('clase_slam')
    ctl_share = get_package_share_directory('clase_control')
    mapeo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'mapeo.launch.py')))
    ctl = Node(
        package='clase_control', executable='go_to_pose', name='go_to_pose', output='screen',
        parameters=[os.path.join(ctl_share, 'config', 'control.yaml'),
                    {'pose_source': 'tf', 'global_frame': 'map',
                     'goal': [0.0, 0.0, 0.0]}])     # quieto hasta recibir /goal_pose
    return LaunchDescription([mapeo, ctl])
