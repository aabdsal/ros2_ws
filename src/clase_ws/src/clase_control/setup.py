import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'clase_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Profesor de la asignatura',
    maintainer_email='profesor@example.com',
    description='Controladores cinemáticos del libro Wheeled Mobile Robotics (caps. 2-3): go_to_pose y traj_tracker.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'go_to_pose = clase_control.go_to_pose:main',
            'traj_tracker = clase_control.traj_tracker:main',
        ],
    },
)
