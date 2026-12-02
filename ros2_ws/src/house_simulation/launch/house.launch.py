import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def generate_launch_description():

    pkg_dir = get_package_share_directory('house_simulation')
    worlds_dir = os.path.join(pkg_dir, 'worlds')
    world_file = PathJoinSubstitution([worlds_dir, LaunchConfiguration('world')])

    gui = LaunchConfiguration('gui')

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
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'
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

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo GUI'),
        DeclareLaunchArgument('world', default_value='house.sdf',
                              description='World file inside worlds/'),
        gazebo,
        gazebo_headless,
        bridge,
        robot_state_publisher
    ])