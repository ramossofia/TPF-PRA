from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tpf_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        # mision_sim.launch.py y los launch de tpf_nav buscan aca mapa_cafe.yaml
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sofia Ramos',
    maintainer_email='ramossofia2408@gmail.com',
    description='TP Final PRA - Parte A: FastSLAM con grilla de ocupacion',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'slam = tpf_slam.slam_node:main',
        ],
    },
)
