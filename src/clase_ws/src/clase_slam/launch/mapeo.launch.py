"""Simulador + slam_toolbox (online asíncrono) + RViz con Fixed Frame = map.

  ros2 launch clase_slam mapeo.launch.py
  # en otra terminal, mover el robot:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_share = get_package_share_directory('clase_sim')
    slam_share = get_package_share_directory('clase_slam')
    st_share = get_package_share_directory('slam_toolbox')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('error_wheel_separation', default_value='0.0'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(slam_share, 'config', 'mapeo.yaml')),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'rviz': lc('rviz'),
            'rviz_config': os.path.join(sim_share, 'rviz', 'slam.rviz'),
            'ground_truth_frame': 'map',      # map de SLAM ~ mundo (empieza en la pose inicial)
            'error_wheel_separation': lc('error_wheel_separation'),
        }.items())
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(st_share, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': lc('slam_params_file'),
                          'use_sim_time': 'false'}.items())   # el simulador usa reloj real
    return LaunchDescription(args + [sim, slam])
