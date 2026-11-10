#!/usr/bin/env python3
"""
SLAM en simulacion: Gazebo + odometria que deriva + FastSLAM + RViz.

    ros2 launch tpf_slam slam_sim.launch.py              # mundo cafe
    ros2 launch tpf_slam slam_sim.launch.py world:=/ruta/a/otro.world
    ros2 launch tpf_slam slam_sim.launch.py num_particles:=50

A diferencia de custom_map/cafe.launch.py, aca NO hay map_server ni el TF fijo
map -> odom: los dos los publica el SLAM.
"""
import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CLASSIC_LAUNCH = os.path.join('yahboom_robostack_M_silycon', 'launch', 'simulation.launch.py')


def _find_classic_launch(pkg_custom):
    candidates = []
    if os.environ.get('PIXI_PROJECT_ROOT'):
        candidates.append(os.path.join(os.environ['PIXI_PROJECT_ROOT'], CLASSIC_LAUNCH))
    candidates.append(os.path.join(
        os.path.abspath(os.path.join(pkg_custom, '..', '..', '..', '..')), CLASSIC_LAUNCH))
    for c in candidates:
        if os.path.isfile(c):
            return c
    raise RuntimeError('No encuentro el bring-up de Gazebo Classic. Busque en:\n  '
                       + '\n  '.join(candidates)
                       + '\nCorre esto con `pixi run -e classic ...` o pasa backend:=fortress.')


def _simulator(context):
    pkg_custom = get_package_share_directory('custom_map')
    pkg_slam = get_package_share_directory('tpf_slam')
    cfg = context.launch_configurations
    backend = cfg.get('backend', 'auto')
    if backend == 'auto':
        backend = 'classic' if platform.system() == 'Darwin' else 'fortress'
    models = os.path.join(pkg_custom, 'models')
    actions = []

    if backend == 'classic':
        world = cfg.get('world') or os.path.join(pkg_custom, 'worlds', 'cafe_classic.world')
        actions += [
            AppendEnvironmentVariable('GAZEBO_MODEL_PATH', models),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_find_classic_launch(pkg_custom)),
                launch_arguments={'world': world, 'use_sim_time': 'true',
                                  'gui': cfg.get('gui', 'true'), 'rviz': 'false'}.items()),
            # /calc_odom (odometria que deriva): el bring-up de Classic no la lanza
            Node(package='yahboom_rosmaster_gazebo', executable='calculated_odometry.py',
                 name='cmd_vel_odometry', output='screen',
                 parameters=[{'use_sim_time': True, 'publish_rate': 50.0,
                              'odom_frame_id': 'odom', 'base_frame_id': 'calc_base',
                              'timeout': 0.5}]),
        ]
        gt_topic = '/odom'
    else:
        pkg_gz = get_package_share_directory('yahboom_rosmaster_gazebo')
        world = cfg.get('world') or os.path.join(pkg_custom, 'worlds', 'cafe.world')
        actions += [
            AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', models),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    pkg_gz, 'launch', 'rosmaster_gazebo_fortress.launch.py')),
                launch_arguments={'world': world, 'use_sim_time': 'true',
                                  'rviz': 'false'}.items()),
        ]
        gt_topic = '/ground_truth/odom'

    overrides = {'use_sim_time': True}
    if cfg.get('num_particles'):
        overrides['num_particles'] = int(cfg['num_particles'])
    if cfg.get('resolution'):
        overrides['resolution'] = float(cfg['resolution'])

    actions += [
        Node(package='tpf_slam', executable='slam', name='tpf_slam', output='screen',
             parameters=[os.path.join(pkg_slam, 'config', 'slam_sim.yaml'), overrides]),
        # Camino real (verde) para comparar contra /slam_path
        Node(package='tp_parcial', executable='ground_truth_path', name='ground_truth_path',
             output='screen',
             parameters=[{'use_sim_time': True, 'ground_truth_topic': gt_topic}]),
    ]
    if cfg.get('rviz', 'true').lower() in ('true', '1', 'yes'):
        actions.append(TimerAction(period=8.0, actions=[Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', os.path.join(pkg_slam, 'rviz', 'slam.rviz')],
            parameters=[{'use_sim_time': True}])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='auto',
                              description='auto, classic (macOS) o fortress'),
        DeclareLaunchArgument('world', default_value='', description='vacio = cafe'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('num_particles', default_value=''),
        DeclareLaunchArgument('resolution', default_value=''),
        OpaqueFunction(function=_simulator),
    ])
