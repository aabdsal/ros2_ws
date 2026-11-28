import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'clase_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Profesor de la asignatura',
    maintainer_email='profesor@example.com',
    description='Simulador cinemático de un robot diferencial con LiDAR para las prácticas de control y SLAM.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'simulador = clase_sim.sim_node:main',
        ],
    },
)
