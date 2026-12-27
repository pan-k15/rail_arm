from setuptools import setup

setup(
    name='robot_action',
    version='0.1.0',
    packages=['robot_action'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_action']),
        ('share/robot_action', ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Rail Arm maintainer',
    maintainer_email='maintainer@example.com',
    description='Action server that moves the Rail Arm to named poses and points.',
    license='Proprietary',
    entry_points={'console_scripts': ['robot_action_server = robot_action.robot_action_server:main']},
)
