"""Everything that runs ON THE LAPTOP (mission control).

  ros2 launch rover_cat_hardware laptop.launch.py              # joystick + RViz + virtual-map window
  ros2 launch rover_cat_hardware laptop.launch.py twin:=true   # ... + Gazebo digital twin of the real rover
  ros2 launch rover_cat_hardware laptop.launch.py joy:=false   # joystick plugged into the Jetson instead

Bandwidth (rule book: <= 4,000 kbps average): RViz here only subscribes to light topics
(TF, /odom, /robot_pose, /virtual_map, /mission/path and the /viz/... JPEGs).
Do NOT add /camera/camera/... raw image or point-cloud displays: each is 50-70 Mbps.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    hw = get_package_share_directory('rover_cat_hardware')
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('joy', default_value='true'),
        DeclareLaunchArgument('joy_dev', default_value='/dev/rover_joy',
                              description='udev symlink; /dev/input/js0 also works'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('viewer', default_value='true', description='2-D virtual map window'),
        DeclareLaunchArgument('twin', default_value='false', description='Gazebo twin driven by the real pose'),
        DeclareLaunchArgument('arena_config', default_value=os.path.join(hw, 'config', 'arena_hw.yaml')),

        Node(package='joy_linux', executable='joy_linux_node', name='joy', output='screen',
             condition=IfCondition(lc('joy')),
             parameters=[{'dev': lc('joy_dev'), 'deadzone': 0.05, 'autorepeat_rate': 20.0}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log', condition=IfCondition(lc('rviz')),
             arguments=['-d', os.path.join(hw, 'rviz', 'rover.rviz')]),
        Node(package='rover_cat_autonomy', executable='map_viewer', name='map_viewer', output='screen',
             condition=IfCondition(lc('viewer')),
             parameters=[os.path.join(hw, 'config', 'autonomy_hw.yaml'), {'arena_config': lc('arena_config')}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(hw, 'launch', 'twin.launch.py')),
                                 condition=IfCondition(lc('twin'))),
    ])
