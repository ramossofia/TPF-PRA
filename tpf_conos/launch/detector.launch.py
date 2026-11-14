#!/usr/bin/env python3
"""Solo el detector, para ajustarlo en vivo o sobre un rosbag:

  ros2 bag play <bag> --clock        (en otra terminal)
  ros2 launch tpf_conos detector.launch.py use_sim_time:=true
  ros2 run rqt_image_view rqt_image_view /conos/debug
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("tpf_conos")
    return LaunchDescription([
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(share, "config", "conos_real.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("image_topic", default_value="/cam_1/color/image_raw"),
        Node(package="tpf_conos", executable="detector", name="detector_conos", output="screen",
             parameters=[LaunchConfiguration("params_file"),
                         {"use_sim_time": LaunchConfiguration("use_sim_time"),
                          "image_topic": LaunchConfiguration("image_topic")}]),
    ])
