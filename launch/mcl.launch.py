#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic',
        default_value='scan',
        description='Laser scan topic name'
    )
    
    map_topic_arg = DeclareLaunchArgument(
        'map_topic',
        default_value='map',
        description='Occupancy grid map topic name'
    )
    
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='odom',
        description='Odometry topic name'
    )
    
    # Get launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    scan_topic = LaunchConfiguration('scan_topic')
    map_topic = LaunchConfiguration('map_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    
    # Find package share directory
    pkg_share = FindPackageShare('als_ros2')
    
    # Path to config file
    config_file = PathJoinSubstitution([
        pkg_share,
        'config',
        'mcl.yaml'
    ])
    
    # MCL Node
    mcl_node = Node(
        package='als_ros2',
        executable='als_mcl_node',
        name='mcl_node',
        output='screen',
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('scan', scan_topic),
            ('map', map_topic),
            ('odom', odom_topic),
        ]
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        scan_topic_arg,
        map_topic_arg,
        odom_topic_arg,
        mcl_node
    ])
