"""Everything that runs ON THE ROVER (Jetson, inside Docker).

  ros2 launch rover_cat_hardware jetson.launch.py                 # full stack
  ros2 launch rover_cat_hardware jetson.launch.py autonomy:=false # drive + bucket + camera only
  ros2 launch rover_cat_hardware jetson.launch.py joy:=true       # joystick plugged into the Jetson

Nodes
  camera          realsense2_camera (colour + aligned depth + IMU, 640x480 @ 15 Hz)
  drive           robot_drive_node   /cmd_vel -> 4x RS01 on can0, /wheel_odom
  imu             imu_rover_node     /camera/camera/imu -> /imu/data_raw, /imu/data
  odom            rover_odom_node    /wheel_odom + /imu/data_raw -> /odom, TF odom->base_link
  bucket          bucket_driver      /bucket_*/cmd_pos -> ESP32, /bucket/state, /joint_states
  description     robot_state_publisher (URDF from rover_cat_autonomy) -> TF for RViz
  supervisor      rover_supervisor   /joy -> modes, teleop, auto-dig/-dump, the ONLY /cmd_vel publisher
  autonomy        aruco_localizer + obstacle_mapper (sim code + real-camera fixes), mission_controller (sim code)
  relay           telemetry_relay    small JPEGs for the laptop (4 Mbps rule)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    hw = get_package_share_directory('rover_cat_hardware')
    sim = get_package_share_directory('rover_cat_autonomy')
    lc = LaunchConfiguration
    hw_params = lc('hw_params')
    auto_params = lc('autonomy_params')
    arena = lc('arena_config')
    common = {'arena_config': arena, 'use_sim_time': False}
    with open(os.path.join(sim, 'urdf', 'rover_cat.urdf')) as f:
        urdf = f.read()

    def on(name):
        return IfCondition(lc(name))

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(hw, 'launch', 'camera.launch.py')), condition=on('camera'))

    return LaunchDescription([
        DeclareLaunchArgument('hw_params', default_value=os.path.join(hw, 'config', 'hardware.yaml')),
        DeclareLaunchArgument('autonomy_params', default_value=os.path.join(hw, 'config', 'autonomy_hw.yaml')),
        DeclareLaunchArgument('arena_config', default_value=os.path.join(hw, 'config', 'arena_hw.yaml')),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true', description='imu_rover_node (camera IMU filter)'),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('bucket', default_value='true'),
        DeclareLaunchArgument('autonomy', default_value='true'),
        DeclareLaunchArgument('relay', default_value='true'),
        DeclareLaunchArgument('joy', default_value='false', description='joystick on the Jetson instead of the laptop'),
        DeclareLaunchArgument('joy_dev', default_value='/dev/rover_joy'),

        camera,
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'publish_frequency': 10.0}]),
        Node(package='rover_cat_hardware', executable='drive_node', name='robot_drive_node', output='screen',
             parameters=[hw_params], remappings=[('odom', 'wheel_odom')],
             respawn=True, respawn_delay=3.0, condition=on('drive')),
        Node(package='rover_cat_hardware', executable='imu_node', name='imu_rover_node', output='screen',
             parameters=[hw_params], respawn=True, respawn_delay=2.0, condition=on('imu')),
        Node(package='rover_cat_hardware', executable='odom_node', name='rover_odom_node', output='screen',
             parameters=[hw_params], respawn=True, respawn_delay=2.0),
        Node(package='rover_cat_hardware', executable='bucket_driver', name='bucket_driver', output='screen',
             parameters=[hw_params], respawn=True, respawn_delay=2.0, condition=on('bucket')),
        Node(package='rover_cat_hardware', executable='rover_supervisor', name='rover_supervisor', output='screen',
             parameters=[hw_params], respawn=True, respawn_delay=1.0),
        Node(package='joy_linux', executable='joy_linux_node', name='joy', output='screen', condition=on('joy'),
             parameters=[{'dev': lc('joy_dev'), 'deadzone': 0.05, 'autorepeat_rate': 20.0}]),
        Node(package='rover_cat_hardware', executable='telemetry_relay', name='telemetry_relay', output='screen',
             parameters=[hw_params], condition=on('relay')),

        # the simulation's autonomy nodes, unchanged; the mission's outputs go to the supervisor
        TimerAction(period=3.0, actions=[
            # real-camera subclasses: trust camera_info, correct lens distortion (perception_hw.py)
            Node(package='rover_cat_hardware', executable='aruco_localizer_hw', name='aruco_localizer',
                 output='screen', parameters=[auto_params, common], respawn=True, condition=on('autonomy')),
            Node(package='rover_cat_hardware', executable='obstacle_mapper_hw', name='obstacle_mapper',
                 output='screen', parameters=[auto_params, common], respawn=True, condition=on('autonomy')),
            Node(package='rover_cat_autonomy', executable='mission_controller', name='mission_controller',
                 output='screen', parameters=[auto_params, common], respawn=True, condition=on('autonomy'),
                 remappings=[('/cmd_vel', '/auto/cmd_vel'),
                             ('/bucket_lift/cmd_pos', '/auto/bucket_lift/cmd_pos'),
                             ('/bucket_tilt/cmd_pos', '/auto/bucket_tilt/cmd_pos')]),
        ]),
    ])
