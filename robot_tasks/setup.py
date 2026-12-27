from glob import glob

from setuptools import setup

NODES = ['mission_api', 'rail_station_picker', 'safety_monitor', 'sim_homing', 'startup']

setup(
    name='robot_tasks',
    version='0.1.0',
    packages=['robot_tasks'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_tasks']),
        ('share/robot_tasks', ['package.xml']),
        ('share/robot_tasks/launch', glob('launch/*.py')),
        ('share/robot_tasks/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Rail Arm maintainer',
    maintainer_email='maintainer@example.com',
    description='Job queue, safety monitor, HTTP API and bringup of the Rail Arm.',
    license='Proprietary',
    entry_points={'console_scripts': [f'{n} = robot_tasks.{n}:main' for n in NODES]},
)
