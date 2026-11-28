"""Simulador + go_to_pose (ej. 3.3: de [1, 0, 100 deg] a [4, 4, 0 deg]).

  ros2 launch clase_control go_to_pose.launch.py
  ros2 launch clase_control go_to_pose.launch.py k_w:=25.0 k_v:=0.1 rate:=10.0 tau_motor:=0.0 alpha_max:=100.0
      # K*Ts = 2.5 con motor ideal y sin saturar: el lazo discreto oscila
  ros2 launch clase_control go_to_pose.launch.py sim:=false             # robot real o Gazebo
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('clase_sim')
    ctl_share = get_package_share_directory('clase_control')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('k_w', default_value='5.0'),
        DeclareLaunchArgument('k_v', default_value='0.8'),
        DeclareLaunchArgument('rate', default_value='50.0'),
        DeclareLaunchArgument('error_wheel_separation', default_value='0.0'),
        DeclareLaunchArgument('tau_motor', default_value='0.1'),
        DeclareLaunchArgument('alpha_max', default_value='4.0'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={'x0': '1.0', 'y0': '0.0', 'yaw0_deg': '100.0',
                          'rviz': lc('rviz'),
                          'error_wheel_separation': lc('error_wheel_separation'),
                          'tau_motor': lc('tau_motor'), 'alpha_max': lc('alpha_max')}.items(),
        condition=IfCondition(lc('sim')))
    ctl = Node(
        package='clase_control', executable='go_to_pose', name='go_to_pose', output='screen',
        parameters=[os.path.join(ctl_share, 'config', 'control.yaml'),
                    {'k_w': ParameterValue(lc('k_w'), value_type=float),
                     'k_v': ParameterValue(lc('k_v'), value_type=float),
                     'rate': ParameterValue(lc('rate'), value_type=float)}])
    return LaunchDescription(args + [sim, ctl])
