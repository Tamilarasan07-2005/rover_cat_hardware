"""RealSense D455 for the rover: colour + depth aligned to colour + IMU (gyro/accel united).

Differences from the command in det.txt, to save Xavier CPU and Wi-Fi:
  * 15 fps instead of 30, infra1/infra2 off, point cloud off (nothing on the robot uses them).
  * spatial + temporal depth filters on (real sand depth is noisy; Gazebo's was perfect).
  * IMU on (needs the RSUSB librealsense build in your jetson_ros_humble image, as in det.txt).
Override anything: ros2 launch rover_cat_hardware camera.launch.py fps:=30 pointcloud:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    lc = LaunchConfiguration
    profile = PythonExpression(["'640x480x' + '", lc('fps'), "'"])
    rs = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('realsense2_camera'),
                                                   'launch', 'rs_launch.py')),
        launch_arguments={
            'camera_namespace': 'camera', 'camera_name': 'camera',
            'enable_color': 'true', 'enable_depth': 'true', 'align_depth.enable': 'true',
            'enable_infra1': 'false', 'enable_infra2': 'false',
            'pointcloud.enable': lc('pointcloud'),
            'enable_gyro': lc('imu'), 'enable_accel': lc('imu'), 'unite_imu_method': '2',
            'rgb_camera.color_profile': profile,
            'depth_module.depth_profile': profile,
            'initial_reset': 'true',
            # real depth is noisy on sand (the Gazebo depth was perfect): edge-preserving spatial
            # filter + temporal filter cut speckle and flying pixels before the obstacle mapper sees them
            'spatial_filter.enable': 'true',
            'temporal_filter.enable': 'true',
            'depth_module.visual_preset': lc('depth_preset'),
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('fps', default_value='15'),
        DeclareLaunchArgument('pointcloud', default_value='false'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('depth_preset', default_value='1',
                              description='D400 preset: 1 default, 3 high accuracy (fewer false points), 4 high density'),
        rs,
    ])
