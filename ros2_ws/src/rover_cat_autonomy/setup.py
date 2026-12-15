import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_cat_autonomy'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.STL')),
        (os.path.join('share', package_name, 'tools'), glob('tools/*.py')),
        (os.path.join('share', package_name, 'docs'), glob('docs/*.png')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vishwa Muthulingam',
    maintainer_email='vishwa@example.com',
    description='ArUco localisation + virtual map + autonomous excavate/dump for rover_cat',
    license='MIT',
    entry_points={
        'console_scripts': [
            'aruco_localizer = rover_cat_autonomy.nodes.aruco_localizer:main',
            'obstacle_mapper = rover_cat_autonomy.nodes.obstacle_mapper:main',
            'mission_controller = rover_cat_autonomy.nodes.mission_controller:main',
            'map_viewer = rover_cat_autonomy.nodes.map_viewer:main',
        ],
    },
)
