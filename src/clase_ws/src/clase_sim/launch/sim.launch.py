"""Simulador + robot_state_publisher (+ RViz opcional).

Ejemplos:
  ros2 launch clase_sim sim.launch.py
  ros2 launch clase_sim sim.launch.py x0:=1.0 y0:=0.0 yaw0_deg:=100 rviz:=true
  ros2 launch clase_sim sim.launch.py error_wheel_separation:=0.05   # odometría con deriva
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('clase_sim')
    with open(os.path.join(share, 'urdf', 'robot.urdf')) as f:
        urdf = f.read()

    args = {
        'x0': '0.0', 'y0': '0.0', 'yaw0_deg': '0.0',
        'error_wheel_separation': '0.0', 'ruido_odom': '0.01',
        'tau_motor': '0.1', 'alpha_max': '4.0', 'cmd_vel_stamped': 'true',
        'ground_truth_frame': 'odom',
        'rviz': 'false',
        'rviz_config': os.path.join(share, 'rviz', 'control.rviz'),
    }
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    lc = LaunchConfiguration

    sim = Node(
        package='clase_sim', executable='simulador', name='simulador', output='screen',
        parameters=[
            os.path.join(share, 'config', 'sim.yaml'),
            {
                'x0': ParameterValue(lc('x0'), value_type=float),
                'y0': ParameterValue(lc('y0'), value_type=float),
                'yaw0_deg': ParameterValue(lc('yaw0_deg'), value_type=float),
                'error_wheel_separation': ParameterValue(lc('error_wheel_separation'), value_type=float),
                'ruido_odom': ParameterValue(lc('ruido_odom'), value_type=float),
                'tau_motor': ParameterValue(lc('tau_motor'), value_type=float),
                'alpha_max': ParameterValue(lc('alpha_max'), value_type=float),
                'cmd_vel_stamped': ParameterValue(lc('cmd_vel_stamped'), value_type=bool),
                'ground_truth_frame': lc('ground_truth_frame'),
            },
        ])

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': urdf}])

    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', lc('rviz_config')],
                condition=IfCondition(lc('rviz')), output='log')

    return LaunchDescription(decl + [sim, rsp, rviz])