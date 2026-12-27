from setuptools import setup

setup(
    name='robot_services',
    version='0.1.0',
    packages=['robot_services'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_services']),
        ('share/robot_services', ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Rail Arm maintainer',
    maintainer_email='maintainer@example.com',
    description='Services that tell the state of the Rail Arm and check poses, without moving it.',
    license='Proprietary',
    entry_points={'console_scripts': ['robot_service_server = robot_services.robot_service_server:main']},
)
