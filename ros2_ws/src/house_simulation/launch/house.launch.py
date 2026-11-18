import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription
from launch.actions import ExecuteProcess, AppendEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():

    pkg_dir = get_package_share_directory('house_simulation')
    world_file = os.path.join(pkg_dir, 'worlds', 'house.sdf')

    # Lets gz find model://robodog (meshes still come from turtlebot3_common
    # via the GZ_SIM_RESOURCE_PATH set in the README)
    model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg_dir, 'models'))

    motor_params = os.path.join(
        get_package_share_directory('robodog_control'), 'config', 'motor_params.yaml')

    gazebo = ExecuteProcess(
        cmd=[
            'gz', 'sim',
            '-r',
            world_file
        ],
        output='screen'
    )

    bridge = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            # /cmd_vel and /odom are no longer bridged: motor_driver consumes
            # /cmd_vel and wheel_odometry publishes /odom on the ROS side.
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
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
        model_path,
        gazebo,
        bridge,
        robot_state_publisher,
        motor_driver,
        wheel_odometry,
    ])