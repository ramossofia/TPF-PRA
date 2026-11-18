#!/usr/bin/env python3
"""
SLAM con el robot real o con un rosbag.

Robot en vivo (sin ROS_LOCALHOST_ONLY, misma red y ROS_DOMAIN_ID que el robot):
    ros2 launch tpf_slam slam_real.launch.py

Rosbag:
    ros2 launch tpf_slam slam_real.launch.py use_sim_time:=true
    ros2 bag play <bag> --clock

Diferencias con la simulacion: la odometria es /odom y el /scan es BEST_EFFORT
(el nodo ya usa qos_profile_sensor_data).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _nodes(context):
    cfg = context.launch_configurations
    pkg = get_package_share_directory('tpf_slam')
    use_sim_time = cfg.get('use_sim_time', 'false').lower() == 'true'
    overrides = {'use_sim_time': use_sim_time, 'odom_topic': cfg.get('odom_topic', '/odom')}
    if cfg.get('num_particles'):
        overrides['num_particles'] = int(cfg['num_particles'])
    nodes = [Node(package='tpf_slam', executable='slam', name='tpf_slam', output='screen',
                  parameters=[os.path.join(pkg, 'config', 'slam_real.yaml'), overrides])]
    if cfg.get('rviz', 'true').lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', output='screen',
                          arguments=['-d', os.path.join(pkg, 'rviz', 'slam.rviz')],
                          parameters=[{'use_sim_time': use_sim_time}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true al reproducir un rosbag con --clock'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('num_particles', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_nodes),
    ])
