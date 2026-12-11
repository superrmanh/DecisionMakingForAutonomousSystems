import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'bin_picking_manipulation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(include=[package_name, f'{package_name}.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alejandro Garcia',
    maintainer_email='garcacr@chalmers.se',
    description='Grasp planning and MoveIt-based pick and place skills of TIAGo for bin picking',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'manipulation_node = bin_picking_manipulation.manipulation_node:main',
            'sim_grasp_node = bin_picking_manipulation.sim_grasp_node:main',
        ],
    },
)
