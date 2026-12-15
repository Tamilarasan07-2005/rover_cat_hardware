"""Ignition Fortress arena with the ArUco markers + rover_cat spawned at a random legal start pose.

  ros2 launch rover_cat_autonomy sim.launch.py                     # random N/E/S/W start in the start zone
  ros2 launch rover_cat_autonomy sim.launch.py autonomy:=true      # ... and start the autonomy stack too
  ros2 launch rover_cat_autonomy sim.launch.py x:=-3.5 y:=1.5 yaw:=1.57
  ros2 launch rover_cat_autonomy sim.launch.py seed:=7 swing_safe:=true

The URDF's meshes use package://rover_cat/..., so your rover_cat package must be
built and sourced; this launch adds its share folder to IGN_GAZEBO_RESOURCE_PATH.
"""
import math
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    pkg = get_package_share_directory('rover_cat_autonomy')
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    world = lc('world')
    urdf = lc('urdf')
    with open(urdf) as f:
        robot_desc = f.read()

    actions = []
    # make model://rover_cat_autonomy/meshes/... (and model://rover_cat/...) resolvable for Ignition.
    # IGN_GAZEBO_RESOURCE_PATH must contain the *parent* of the package's share dir so that
    # the URI model://rover_cat_autonomy resolves to .../share/rover_cat_autonomy.
    paths = [os.path.join(pkg, 'worlds'), os.path.dirname(pkg)]
    try:
        paths.append(os.path.dirname(get_package_share_directory('rover_cat')))
    except PackageNotFoundError:
        actions.append(LogInfo(msg='[sim.launch] WARNING: package rover_cat not found - rover_cat meshes will not load.'))
    for var in ('IGN_GAZEBO_RESOURCE_PATH', 'GZ_SIM_RESOURCE_PATH'):
        old = os.environ.get(var, '')
        actions.append(SetEnvironmentVariable(var, ':'.join([p for p in paths + [old] if p])))

    # start pose
    if lc('x') == 'random' or lc('y') == 'random' or lc('yaw') == 'random':
        import sys
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        from rover_cat_autonomy.core.arena import ArenaConfig
        from rover_cat_autonomy.core.spawn import random_start_pose, turning_is_safe
        cfg = ArenaConfig.load(lc('arena_config'))
        seed = lc('seed')
        x, y, yaw, facing = random_start_pose(cfg, seed=None if seed in ('', 'none') else int(seed),
                                              swing_safe=lc('swing_safe').lower() == 'true')
        safe = turning_is_safe(cfg, (x, y, yaw))
        actions.append(LogInfo(msg='[sim.launch] random start pose x=%.2f y=%.2f yaw=%.0f deg (facing %s)%s' % (
            x, y, math.degrees(yaw), facing,
            '' if safe else '  NOTE: close to a wall - turning on the spot could touch it; '
                            'use init_search:=false and teleop-lock, or relaunch.')))
    else:
        x, y, yaw = float(lc('x')), float(lc('y')), float(lc('yaw'))

    # headless:=true runs only the Gazebo server (no GUI) - for batch tests / machines without a display
    server_only = '-s ' if lc('headless').lower() == 'true' else ''
    actions += [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                       'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-r -v 3 ' + server_only + world}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]),
        TimerAction(period=3.0, actions=[
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'caterpillar_arena', '-name', 'rover_cat', '-topic', 'robot_description',
                            '-x', '%.3f' % x, '-y', '%.3f' % y, '-z', lc('z'), '-Y', '%.4f' % yaw])]),
    ]
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('rover_cat_autonomy')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'caterpillar_arena_aruco.sdf')),
        DeclareLaunchArgument('urdf', default_value=os.path.join(pkg, 'urdf', 'rover_cat.urdf')),
        DeclareLaunchArgument('arena_config', default_value=os.path.join(pkg, 'config', 'arena.yaml')),
        DeclareLaunchArgument('x', default_value='random'),
        DeclareLaunchArgument('y', default_value='random'),
        DeclareLaunchArgument('yaw', default_value='random'),
        DeclareLaunchArgument('z', default_value='0.46'),
        DeclareLaunchArgument('seed', default_value='none'),
        DeclareLaunchArgument('swing_safe', default_value='false',
                              description='only pick start poses where turning in place cannot touch a wall'),
        DeclareLaunchArgument('autonomy', default_value='false'),
        DeclareLaunchArgument('init_search', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo server only, no GUI'),
        DeclareLaunchArgument('viewer', default_value='true', description='open the 2-D virtual map window'),
        DeclareLaunchArgument('max_cycles', default_value='0'),
        OpaqueFunction(function=_setup),
        TimerAction(period=6.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'autonomy.launch.py')),
            launch_arguments={'arena_config': LaunchConfiguration('arena_config'),
                              'init_search': LaunchConfiguration('init_search'),
                              'viewer': LaunchConfiguration('viewer'),
                              'max_cycles': LaunchConfiguration('max_cycles')}.items(),
            condition=IfCondition(LaunchConfiguration('autonomy')))]),
    ])
