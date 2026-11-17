from glob import glob

from setuptools import setup

package_name = 'group17_task_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ploysirin Yodvanich',
    description='Group 17 forklift task state machine',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pickup_handoff = group17_task_manager.pickup_handoff:main',
            'task_manager = group17_task_manager.task_manager:main',
        ],
    },
)
