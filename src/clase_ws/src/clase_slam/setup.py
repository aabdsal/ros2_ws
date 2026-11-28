import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'clase_slam'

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
    description='Configuración y launch de slam_toolbox (mapeo y localización) sobre el simulador de la clase.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
        ],
    },
)
