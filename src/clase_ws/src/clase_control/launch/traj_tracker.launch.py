"""Simulador + traj_tracker (ej. 3.10: «ocho» de 30 s desde [1.1, 0.8, 0]).

  ros2 launch clase_control traj_tracker.launch.py
  ros2 launch clase_control traj_tracker.launch.py modo:=feedforward   # lazo abierto
  ros2 launch clase_control traj_tracker.launch.py modo:=lineal
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory('clase_sim')
    ctl_share = get_package_share_directory('clase_control')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('modo', default_value='lyapunov'),
        DeclareLaunchArgument('error_wheel_separation', default_value='0.0'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={'x0': '1.1', 'y0': '0.8', 'yaw0_deg': '0.0',
                          'rviz': lc('rviz'),
                          'error_wheel_separation': lc('error_wheel_separation')}.items(),
        condition=IfCondition(lc('sim')))
    ctl = Node(
        package='clase_control', executable='traj_tracker', name='traj_tracker', output='screen',
        parameters=[os.path.join(ctl_share, 'config', 'control.yaml'), {'modo': lc('modo')}])
    return LaunchDescription(args + [sim, ctl])
