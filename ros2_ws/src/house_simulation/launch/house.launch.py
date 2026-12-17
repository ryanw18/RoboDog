import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            ExecuteProcess)
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def generate_launch_description():

    pkg_dir = get_package_share_directory('house_simulation')
    worlds_dir = os.path.join(pkg_dir, 'worlds')
    world_file = PathJoinSubstitution([worlds_dir, LaunchConfiguration('world')])

    gui = LaunchConfiguration('gui')

    # Lets gz find model://robodog (meshes still come from turtlebot3_common
    # via the GZ_SIM_RESOURCE_PATH set in the README)
    model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg_dir, 'models'))

    # Lets gz find custom system plugins such as libbenchmark-moving-objects-system.so
    plugin_path = AppendEnvironmentVariable(
        'GZ_SIM_SYSTEM_PLUGIN_PATH', '/home/ryan/RoboDog/plugins/lib')

    motor_params = os.path.join(
        get_package_share_directory('robodog_control'), 'config', 'motor_params.yaml')

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
        condition=IfCondition(gui)
    )

    # Server only (no Gazebo window), e.g. for headless testing: gui:=false
    gazebo_headless = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', world_file],
        output='screen',
        condition=UnlessCondition(gui)
    )

    # Started as a Node (not `ros2 run` in ExecuteProcess) so that stopping the
    # launch also stops the bridge; an orphaned bridge double-publishes /clock.
    # /cmd_vel and /odom are not bridged: motor_driver consumes /cmd_vel and
    # wheel_odometry publishes /odom on the ROS side.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # Handle pull (handle_pull node -> ApplyLinkWrench system)
            '/world/house/wrench/persistent@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
            '/world/house/wrench/clear@ros_gz_interfaces/msg/Entity]gz.msgs.Entity',
            '/model/robodog/joint/wheel_left_joint/cmd_force@std_msgs/msg/Float64]gz.msgs.Double',
            '/model/robodog/joint/wheel_right_joint/cmd_force@std_msgs/msg/Float64]gz.msgs.Double',
        ],
        output='screen'
    )

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    turtlebot3_launch_dir = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'),
        'launch'
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_launch_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    motor_driver = Node(
        package='robodog_control', executable='motor_driver',
        parameters=[motor_params], output='screen')

    wheel_odometry = Node(
        package='robodog_control', executable='wheel_odometry',
        parameters=[motor_params], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo GUI'),
        DeclareLaunchArgument('world', default_value='house.sdf',
                              description='World file inside worlds/'),
        model_path,
        plugin_path,
        gazebo,
        gazebo_headless,
        bridge,
        robot_state_publisher,
        motor_driver,
        wheel_odometry,
    ])
