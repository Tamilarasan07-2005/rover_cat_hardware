"""Autonomy stack: Gazebo<->ROS bridge + localiser + mapper + mission + virtual map viewer.

  ros2 launch rover_cat_autonomy autonomy.launch.py
  ros2 launch rover_cat_autonomy autonomy.launch.py init_search:=false   # teleop-lock in the start zone first
  ros2 launch rover_cat_autonomy autonomy.launch.py bridge:=false        # if you already run your own bridge
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Ignition Fortress <-> ROS 2 Humble topics ( ] = ROS->Gz, [ = Gz->ROS )
BRIDGE = [
    '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
    '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
    '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
    '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
    '/camera/color/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
    '/camera/color/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
    '/camera/depth/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
    '/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
    '/bucket_lift/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
    '/bucket_tilt/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
]


def generate_launch_description():
    pkg = get_package_share_directory('rover_cat_autonomy')
    cfg = LaunchConfiguration('arena_config')
    params = LaunchConfiguration('params_file')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = {'arena_config': cfg, 'use_sim_time': sim_time}

    return LaunchDescription([
        DeclareLaunchArgument('arena_config', default_value=os.path.join(pkg, 'config', 'arena.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'autonomy.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('bridge', default_value='true', description='start ros_gz_bridge'),
        DeclareLaunchArgument('viewer', default_value='true', description='open the 2-D virtual map window'),
        DeclareLaunchArgument('autostart', default_value='true', description='start the mission immediately'),
        DeclareLaunchArgument('init_search', default_value='true',
                              description='turn in place to find markers (false = teleop-lock in the start zone)'),
        DeclareLaunchArgument('max_cycles', default_value='0', description='0 = run until stopped'),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='rover_cat_bridge',
             arguments=BRIDGE, output='screen', condition=IfCondition(LaunchConfiguration('bridge'))),

        Node(package='rover_cat_autonomy', executable='aruco_localizer', name='aruco_localizer',
             output='screen', parameters=[params, common]),
        Node(package='rover_cat_autonomy', executable='obstacle_mapper', name='obstacle_mapper',
             output='screen', parameters=[params, common]),
        Node(package='rover_cat_autonomy', executable='mission_controller', name='mission_controller',
             output='screen',
             parameters=[params, common, {
                 'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                 'init_search': ParameterValue(LaunchConfiguration('init_search'), value_type=bool),
                 'max_cycles': ParameterValue(LaunchConfiguration('max_cycles'), value_type=int)}]),
        Node(package='rover_cat_autonomy', executable='map_viewer', name='map_viewer', output='screen',
             parameters=[params, common], condition=IfCondition(LaunchConfiguration('viewer'))),
    ])
