from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'amr_navigation'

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
    description='PC1/PC2 AMR navigation bringup, map_loader, and Nav2 configuration.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'map_loader = amr_navigation.map_loader:main',
        ],
    },
)
