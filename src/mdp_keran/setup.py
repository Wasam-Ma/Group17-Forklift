from glob import glob
from setuptools import setup

setup(name='mdp_keran', version='0.1.0', packages=['mdp_keran'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/mdp_keran']),
                  ('share/mdp_keran', ['package.xml']),
                  ('share/mdp_keran/launch', glob('launch/*.launch.py')),
                  ('share/mdp_keran/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['planner = mdp_keran.planner_node:main',
                                        'exploration = mdp_keran.exploration_node:main',
                                        'startup_mapping = mdp_keran.startup_mapping_node:main',
                                        'low_obstacle_map = mdp_keran.low_obstacle_map:main',
                                        'follower = mdp_keran.follower_node:main',
                                        'task_bridge = mdp_keran.task_bridge_node:main',
                                        'vision_guard = mdp_keran.vision_guard_node:main',
                                        'docking_abort = mdp_keran.docking_abort_node:main',
                                        'fixture = mdp_keran.fixture_node:main']})
