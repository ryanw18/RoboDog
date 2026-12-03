"""Scripted handle pull. Start the sim first, then e.g.:

    ros2 launch robodog_control handle_pull.launch.py profile:=step magnitude:=5.0
    ros2 launch robodog_control handle_pull.launch.py profile:=ramp magnitude:=10.0 ramp_time:=5.0
    ros2 launch robodog_control handle_pull.launch.py profile:=sine magnitude:=8.0 freq_hz:=1.0
    ros2 launch robodog_control handle_pull.launch.py profile:=ou magnitude:=6.0 seed:=3 duration:=60.0
    # realistic walking pull: ~5 N +/- 1 N, within 20 deg of straight back, fades in over 2 s
    ros2 launch robodog_control handle_pull.launch.py profile:=ou magnitude:=5.0 ou_sigma:=1.0 \
        ou_angle_sigma_deg:=8.0 ou_angle_max_deg:=20.0 max_force:=8.0 ou_onset_s:=2.0 duration:=0.0

Times are seconds after this node starts (sim time). Anything not exposed here:
ros2 run robodog_control handle_pull --ros-args -p use_sim_time:=true -p <name>:=<value>
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = {  # name: (default, type, description)
    'profile': ('step', str, 'off | step | ramp | sine | ou'),
    'magnitude': ('5.0', float, '[N] step/ramp level, sine peak, OU mean'),
    'angle_deg': ('0.0', float, '[deg] from straight back, + = robot left'),
    't_start': ('2.0', float, '[s] quiet time first (observer baseline)'),
    'duration': ('10.0', float, '[s] pull length, <= 0 = never release'),
    'ramp_time': ('5.0', float, '[s] ramp profile rise time'),
    'freq_hz': ('0.5', float, '[Hz] sine profile'),
    'seed': ('0', int, 'OU random seed (same seed = same pull)'),
    'max_force': ('15.0', float, '[N] hard cap on the pull magnitude'),
    'ou_theta': ('0.5', float, '[1/s] OU spring back to the mean (1/theta = memory time)'),
    'ou_sigma': ('2.0', float, '[N/sqrt(s)] OU magnitude noise; spread = sigma/sqrt(2 theta)'),
    'ou_angle_sigma_deg': ('15.0', float, '[deg/sqrt(s)] OU direction noise'),
    'ou_angle_max_deg': ('45.0', float, '[deg] OU direction cap either side of straight back'),
    'ou_onset_s': ('0.0', float, '[s] OU fade-in time'),
    'inject': ('wheels', str, "wheels (motor_driver wheel load) | wrench (Gazebo link wrench)"),
}


def generate_launch_description():
    params = {'use_sim_time': True}
    params.update({k: ParameterValue(LaunchConfiguration(k), value_type=t)
                   for k, (_, t, _) in ARGS.items()})
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=d, description=desc)
         for k, (d, _, desc) in ARGS.items()]
        + [Node(package='robodog_control', executable='handle_pull',
                parameters=[params], output='screen', emulate_tty=True)])
