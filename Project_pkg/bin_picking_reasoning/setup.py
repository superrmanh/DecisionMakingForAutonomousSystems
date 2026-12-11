import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'bin_picking_reasoning'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(include=[package_name, f'{package_name}.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'knowledge'), glob('knowledge/*')),
        (os.path.join('share', package_name, 'data'), glob('data/*.csv')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alejandro Garcia',
    maintainer_email='garcacr@chalmers.se',
    description='Symbolic predicates, ontology, Prolog reasoning and part selection for TIAGo bin picking',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'reasoner_node = bin_picking_reasoning.reasoner_node:main',
            'part_selector_node = bin_picking_reasoning.part_selector_node:main',
            'train_part_selector = bin_picking_reasoning.train_part_selector:main',
        ],
    },
)
