import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'bin_picking_perception'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(include=[package_name, f'{package_name}.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*.ply')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alejandro Garcia',
    maintainer_email='garcacr@chalmers.se',
    description='Detection and tracking of the parts inside a bin and drop point search for TIAGo bin picking',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bin_inspector_node = bin_picking_perception.bin_inspector_node:main',
            'mesh_to_template = bin_picking_perception.template:main',
        ],
    },
)
