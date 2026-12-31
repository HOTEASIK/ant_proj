from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'amr_central'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='dev@rokey.local',
    description='PC4 central ROS 2 nodes: fleet_planner and webcam_node.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fleet_planner = amr_central.fleet_planner:main',
            'webcam_node = amr_central.webcam_node:main',
        ],
    },
)
