from setuptools import find_packages, setup

package_name = 'amr_mission'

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
    description='PC1/PC2 AMR mission, standalone navigation control, and stop_lock_node safety gate.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_node = amr_mission.mission_node:main',
            'stop_lock_node = amr_mission.stop_lock_node:main',
        ],
    },
)
