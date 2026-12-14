"""Unified ROS 2 launch file for the French Door Cafe Butler system."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch Ignition Gazebo simulation and Restaurant Butler nodes."""
    launch_sim = LaunchConfiguration('launch_sim')
    use_auto_kitchen = LaunchConfiguration('use_auto_kitchen')
    require_kitchen_confirm = LaunchConfiguration('require_kitchen_confirm')
    require_table_confirm = LaunchConfiguration('require_table_confirm')

    params_file = PathJoinSubstitution([
        FindPackageShare('restaurant_butler'),
        'config',
        'butler_params.yaml',
    ])

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('restaurant_butler_description'),
                'launch',
                'ignition.launch.py',
            ])
        ),
        condition=IfCondition(launch_sim),
    )

    robot_controller = Node(
        package='restaurant_butler',
        executable='robot_controller',
        name='robot_controller',
        output='screen',
        parameters=[
            params_file,
            {
                'require_kitchen_confirm': ParameterValue(
                    require_kitchen_confirm, value_type=bool
                ),
                'require_table_confirm': ParameterValue(
                    require_table_confirm, value_type=bool
                ),
            },
        ],
    )

    kitchen_manager = Node(
        package='restaurant_butler',
        executable='kitchen_manager',
        name='kitchen_manager',
        output='screen',
        parameters=[params_file],
        condition=IfCondition(use_auto_kitchen),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'launch_sim',
            default_value='true',
            description='Launch Ignition Gazebo simulation and ROS-GZ bridge',
        ),
        DeclareLaunchArgument(
            'use_auto_kitchen',
            default_value='false',
            description='Auto-confirm kitchen orders via kitchen_manager',
        ),
        DeclareLaunchArgument(
            'require_kitchen_confirm',
            default_value='true',
            description='Require confirmation at the kitchen',
        ),
        DeclareLaunchArgument(
            'require_table_confirm',
            default_value='true',
            description='Require confirmation at customer tables',
        ),
        sim_launch,
        robot_controller,
        kitchen_manager,
    ])
