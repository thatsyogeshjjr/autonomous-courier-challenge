from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'courier_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('launch/*.launch.py')),
        (os.path.join('share', package_name), glob('config/*.yaml')),
        (os.path.join('share', package_name), glob('config/*.rviz'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yogesh',
    maintainer_email='yogeshjajoria2019@gmail.com',
    description=('Bringup, control, mission and experiment nodes for the Autonomous Courier '
                 'Challenge (Tugbot, Nav2, Gazebo Harmonic)'),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wheel_pid = courier_bringup.wheel_pid:main',
            'square_trajectory = courier_bringup.square_trajectory:main',
            'cloud_to_scan = courier_bringup.cloud_to_scan:main',
            'mission_manager = courier_bringup.mission_manager:main',
            'odom_noise = courier_bringup.odom_noise:main',
        ],
    },
)
