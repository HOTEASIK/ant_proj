from glob import glob
from os.path import isfile
from setuptools import setup
mppi = [p for p in glob('mppi/*') if isfile(p)]      # MPPI 실물 주행. 서로 같은 폴더에서 찾으므로 한곳에 둔다
nodes = ['drive', 'tracker', 'safety_watch', 'safety_lock', 'solo_planner']
setup(name='ant_solo', version='0.1.0', packages=['ant_solo'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/ant_solo']), ('share/ant_solo', ['package.xml']), ('share/ant_solo/launch', glob('launch/*.py')), ('share/ant_solo/config', glob('config/*.yaml')),
                  ('share/ant_solo/mppi', mppi), ('share/ant_solo/mppi/profiles', glob('mppi/profiles/*.yaml'))],
      entry_points={'console_scripts': [f'{n} = ant_solo.{n}:main' for n in nodes]})
