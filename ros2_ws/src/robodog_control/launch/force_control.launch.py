"""Handle-force control: disturbance observer + admittance controller.

Straight-line test (sim running via house.launch.py, no Nav2):
    ros2 launch robodog_control force_control.launch.py v_nav:=0.15
With Nav2 (normally started for you by navigation.launch.py admittance:=true):
    ros2 launch robodog_control force_control.launch.py

Any DOB/admittance parameter can be overridden, e.g. g:=15.0 J:=0.012 B:=40.0
(defaults come from config/motor_params.yaml).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def nodes(context):
    cfg = os.path.join(get_package_share_directory('robodog_control'), 'config', 'motor_params.yaml')
    arg = lambda k: context.launch_configurations[k]
    dob_over = {k: float(arg(k)) for k in ('J', 'b', 'g') if arg(k)}
    adm_over = {k: float(arg(k)) for k in ('M', 'B', 'f_deadband') if arg(k)}
    adm_over['v_nav_const'] = float(arg('v_nav'))
    adm_over['straight_time'] = float(arg('straight_time'))
    return [
        Node(package='robodog_control', executable='dob', name='dob',
             parameters=[cfg, dob_over], output='screen', emulate_tty=True),
        Node(package='robodog_control', executable='admittance', name='admittance',
             parameters=[cfg, adm_over], output='screen', emulate_tty=True),
        # red/blue 3D arrows for the true and estimated pull (Gazebo + RViz)
        Node(package='robodog_control', executable='force_arrows', name='force_arrows',
             parameters=[{'use_sim_time': True}], output='screen', emulate_tty=True),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('v_nav', default_value='-1.0',
                              description='>= 0: straight line at this speed; < 0: follow Nav2'),
        DeclareLaunchArgument('straight_time', default_value='12.0',
                              description='[s] straight mode: stop after this long (3 m to the wall)'),
        *[DeclareLaunchArgument(k, default_value='', description='override motor_params.yaml')
          for k in ('J', 'b', 'g', 'M', 'B', 'f_deadband')],
        OpaqueFunction(function=nodes),
    ])
