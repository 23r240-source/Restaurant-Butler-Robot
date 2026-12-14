import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():

    world = PathJoinSubstitution([
        FindPackageShare('restaurant_butler_description'),
        'worlds',
        'restaurant_ignition.sdf'
    ])

    xacro_file = PathJoinSubstitution([
        FindPackageShare('restaurant_butler_description'),
        'urdf',
        'restaurant_butler_ignition.urdf.xacro'
    ])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', world],
        output='screen'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True}
        ],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'restaurant_world',
            '-topic', '/robot_description',
            '-name', 'restaurant_butler',
            '-x', '0',
            '-y', '0',
            '-z', '0'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        bridge,
        TimerAction(
            period=5.0,
            actions=[spawn_robot]
        )
    ])
