"""Simulador + slam_toolbox en modo localización sobre un grafo serializado.

  ros2 launch clase_slam localizacion.launch.py mapa:=$HOME/mapas/laboratorio

'mapa' es la ruta SIN extensión del grafo guardado con /slam_toolbox/serialize_map
(ficheros .posegraph y .data). La pose inicial en el mapa es map_start_pose del YAML
([0, 0, 0], la de arranque del simulador); si no coincide, corrígela con «2D Pose Estimate».
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _slam(context):
    st_share = get_package_share_directory('slam_toolbox')
    base = LaunchConfiguration('slam_params_file').perform(context)
    mapa = os.path.expanduser(LaunchConfiguration('mapa').perform(context))
    if not os.path.exists(mapa + '.posegraph'):
        raise RuntimeError(f'No encuentro {mapa}.posegraph: guarda antes el mapa con '
                           '/slam_toolbox/serialize_map (ver README)')
    with open(base) as f:
        params = yaml.safe_load(f)
    params['slam_toolbox']['ros__parameters']['map_file_name'] = mapa
    tmp = tempfile.NamedTemporaryFile('w', suffix='_localizacion.yaml', delete=False)
    yaml.safe_dump(params, tmp)
    tmp.close()
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(st_share, 'launch', 'localization_launch.py')),
        launch_arguments={'slam_params_file': tmp.name, 'use_sim_time': 'false'}.items())]


def generate_launch_description():
    sim_share = get_package_share_directory('clase_sim')
    slam_share = get_package_share_directory('clase_slam')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('mapa', description='Ruta sin extensión del grafo serializado'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(slam_share, 'config', 'localizacion.yaml')),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': lc('rviz'),
                          'rviz_config': os.path.join(sim_share, 'rviz', 'slam.rviz'),
                          'ground_truth_frame': 'map'}.items())
    return LaunchDescription(args + [sim, OpaqueFunction(function=_slam)])
