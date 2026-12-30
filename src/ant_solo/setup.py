from glob import glob
from setuptools import setup
nodes = ['drive', 'tracker', 'safety_watch', 'safety_lock', 'solo_planner']
setup(name='ant_solo', version='0.1.0', packages=['ant_solo'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/ant_solo']), ('share/ant_solo', ['package.xml']), ('share/ant_solo/launch', glob('launch/*.py')), ('share/ant_solo/config', glob('config/*.yaml'))],
      entry_points={'console_scripts': [f'{n} = ant_solo.{n}:main' for n in nodes]})
