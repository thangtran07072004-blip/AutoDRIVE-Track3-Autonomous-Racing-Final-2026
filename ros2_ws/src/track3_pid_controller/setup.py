from glob import glob
from setuptools import setup

package_name = 'track3_pid_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/waypoints', glob('waypoints/*.csv')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Track 3 project',
    maintainer_email='',
    description='ROS 2 PID and Pure Pursuit controller for AutoDRIVE Track 3.',
    license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'pid_controller_node = track3_pid_controller.pid_controller_node:main',
        'track3_tf_broadcaster = track3_pid_controller.track3_tf_broadcaster:main',
        'teleop_keyboard = track3_pid_controller.teleop_keyboard:main',
    ]},
)
