"""Gazebo digital twin on the LAPTOP: the simulated arena, with rover_cat placed wherever the
REAL rover is (from /robot_pose, or /odom before the first marker fix) and the bucket joints
following the real actuator/servo.

Gazebo is only a viewer here.  Nothing is bridged from Gazebo to ROS (no /clock, /odom, /imu
or camera topics), so the simulated sensors can never reach the real robot's nodes, and no
robot_state_publisher is started (the Jetson's one is the only source of /robot_description).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = get_package_share_directory('rover_cat_autonomy')
    lc = LaunchConfiguration
    paths = [os.path.join(sim, 'worlds'), os.path.dirname(sim)]
    env = []
    for var in ('IGN_GAZEBO_RESOURCE_PATH', 'GZ_SIM_RESOURCE_PATH'):
        env.append(SetEnvironmentVariable(var, ':'.join(paths + [os.environ.get(var, '')])))
    return LaunchDescription(env + [
        DeclareLaunchArgument('world', default_value=os.path.join(sim, 'worlds', 'caterpillar_arena_aruco.sdf')),
        DeclareLaunchArgument('urdf', default_value=os.path.join(sim, 'urdf', 'rover_cat.urdf')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                       'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r -v 1 ', lc('world')]}.items()),
        TimerAction(period=3.0, actions=[
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'caterpillar_arena', '-name', 'rover_cat', '-file', lc('urdf'),
                            '-x', '-3.5', '-y', '1.5', '-z', '0.46']),
        ]),
        # ROS -> Gazebo only (']'): the twin's bucket follows the real one
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='twin_bridge', output='screen',
             arguments=['/bucket_lift/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double',
                        '/bucket_tilt/cmd_pos@std_msgs/msg/Float64]ignition.msgs.Double'],
             remappings=[('/bucket_lift/cmd_pos', '/twin/bucket_lift/cmd_pos'),
                         ('/bucket_tilt/cmd_pos', '/twin/bucket_tilt/cmd_pos')]),
        TimerAction(period=5.0, actions=[
            Node(package='rover_cat_hardware', executable='twin_sync', name='twin_sync', output='screen')]),
    ])
