"""Autonomous navigation in the house world.

Starts Gazebo + bridge (house.launch.py), the EKF (odom -> base_footprint),
and Nav2 with map_server + AMCL (map -> odom) on the pre-built global map,
plus RViz. Send goals with the "Nav2 Goal" tool in RViz.

admittance:=true puts the handle-force controller between Nav2 and the motors:
the collision monitor publishes on /cmd_vel_nav_safe instead of /cmd_vel, and
robodog_control/force_control.launch.py (DOB + admittance) is started, which
publishes the final /cmd_vel.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_dir = get_package_share_directory('house_simulation')
    nav2_dir = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')
    gui = LaunchConfiguration('gui')
    admittance = LaunchConfiguration('admittance')
    world = LaunchConfiguration('world')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    args = [
        DeclareLaunchArgument('world', default_value='house.sdf',
                              description='World file inside worlds/'),
        DeclareLaunchArgument('initial_pose_x', default_value='-3.1',
                              description='AMCL initial pose x'),
        DeclareLaunchArgument('initial_pose_y', default_value='3.45',
                              description='AMCL initial pose y'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0',
                              description='AMCL initial pose yaw'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg_dir, 'maps', 'house.yaml'),
            description='Global map (generated from worlds/house.sdf)'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 parameter file'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo GUI'),
        DeclareLaunchArgument('admittance', default_value='false',
                              description='Route Nav2 through the handle-force admittance controller'),
    ]

    # Only collision_monitor has cmd_vel_out_topic, and only amcl.initial_pose has x/y/yaw.
    nav2_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'cmd_vel_out_topic': PythonExpression(
                ["'cmd_vel_nav_safe' if '", admittance, "' == 'true' else 'cmd_vel'"]),
            'x': initial_pose_x,
            'y': initial_pose_y,
            'yaw': initial_pose_yaw,
        },
        convert_types=True)

    force_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('robodog_control'), 'launch', 'force_control.launch.py')),
        condition=IfCondition(admittance))

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'house.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time, 'gui': gui, 'world': world}.items())

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_dir, 'config', 'ekf.yaml'),
                    {'use_sim_time': use_sim_time}])

    # map_server + AMCL + planner/controller/BT navigator, all under one lifecycle manager.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': nav2_params,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'use_composition': 'False',
        }.items())

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_dir, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='log')

    return LaunchDescription(args + [
        simulation,
        ekf,
        # Give Gazebo time to come up and start publishing /clock, /odom and /scan.
        TimerAction(period=5.0, actions=[nav2, rviz_node, force_control]),
    ])
