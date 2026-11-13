#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Usar el reloj simulado si es true'
    )

    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/particle_odom',
        description='Topico (nav_msgs/Odometry) con la pose que usan el planner y el pure pursuit'
    )

    # Theta* del TP2
    path_planner = Node(
        package='path_planning',
        executable='path_planner',
        name='path_planner',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('/calc_odom', odom_topic)]
    )

    # Pure pursuit del TP2
    pure_pursuit = Node(
        package='path_following',
        executable='pure_pursuit_node',
        name='pure_pursuit_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('/calc_odom', odom_topic)]
    )

    ld = LaunchDescription()
    ld.add_action(use_sim_time_arg)
    ld.add_action(odom_topic_arg)
    ld.add_action(path_planner)
    ld.add_action(pure_pursuit)
    return ld
