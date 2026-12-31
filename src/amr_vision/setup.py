from setuptools import find_packages, setup

package_name = 'amr_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='dev@rokey.local',
    description='PC1/PC2 AMR vision nodes: marker_node and amr_aruco_tracker_node.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'marker_node = amr_vision.marker_node:main',
            'amr_aruco_tracker_node = amr_vision.amr_aruco_tracker_node:main',
        ],
    },
)
