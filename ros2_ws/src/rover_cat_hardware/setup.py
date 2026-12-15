import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_cat_hardware'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vishwa Muthulingam',
    maintainer_email='vishwa@example.com',
    description='Real-robot bringup for rover_cat: RS01 drive, ESP32 bucket, joystick modes, '
                'excavation/dump automation, telemetry and Gazebo twin',
    license='MIT',
    entry_points={
        'console_scripts': [
            'drive_node = rover_cat_hardware.drive_node:main',
            'imu_node = rover_cat_hardware.imu_node:main',
            'odom_node = rover_cat_hardware.odom_node:main',
            'keyboard_teleop = rover_cat_hardware.keyboard_teleop:main',
            'joystick_teleop = rover_cat_hardware.joystick_teleop:main',
            'bucket_driver = rover_cat_hardware.bucket_driver:main',
            'rover_supervisor = rover_cat_hardware.joy_supervisor:main',
            'telemetry_relay = rover_cat_hardware.telemetry_relay:main',
            'twin_sync = rover_cat_hardware.twin_sync:main',
            'aruco_localizer_hw = rover_cat_hardware.perception_hw:main_localizer',
            'obstacle_mapper_hw = rover_cat_hardware.perception_hw:main_mapper',
        ],
    },
)
