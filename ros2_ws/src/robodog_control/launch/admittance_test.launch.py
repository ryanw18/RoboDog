"""Straight-line admittance test: DOB + admittance driving straight + a scripted pull,
all started together so the timing is repeatable. Sim must be running (house.launch.py).

    ros2 launch robodog_control admittance_test.launch.py                       # 5 N step
    ros2 launch robodog_control admittance_test.launch.py magnitude:=12.0       # full stop
    ros2 launch robodog_control admittance_test.launch.py profile:=sine magnitude:=8.0

Defaults: v_nav 0.15 m/s for 12 s (1.8 m; the spawn has ~3 m clear ahead), pull from
t=3 s for 5 s. Reset the robot between runs (see README: set_pose).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC


def generate_launch_description():
    share = get_package_share_directory('robodog_control')
    args = {'v_nav': '0.15', 'straight_time': '12.0', 'profile': 'step', 'magnitude': '5.0',
            't_start': '3.0', 'duration': '5.0', 'freq_hz': '0.5', 'g': '', 'J': '', 'b': ''}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'force_control.launch.py')),
                launch_arguments={k: LC(k) for k in ('v_nav', 'straight_time', 'g', 'J', 'b')}.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'handle_pull.launch.py')),
                launch_arguments={k: LC(k) for k in ('profile', 'magnitude', 't_start', 'duration',
                                                     'freq_hz')}.items()),
        ])
