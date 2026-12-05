"""On the car: start the right-of-way node and both camera detectors.

Start the drivers first with hardware.launch.py (or the course's hardware_only.launch.py, not both).
The centroid detector in this package replaces lane_detection_node; do not start lane_guidance_node,
which would also publish /cmd_vel.

    ros2 launch roundabout_row roundabout.launch.py
    ros2 launch roundabout_row vision_tuning.launch.py

Run this command from the source package root to save GUI tuning directly to its config/roundabout.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    source_params = os.path.abspath(os.path.join("config", "roundabout.yaml"))
    source_marker = os.path.abspath(os.path.join("resource", "roundabout_row"))
    if os.path.isfile(source_marker) and os.path.isfile(source_params):
        params_file = source_params
    else:
        params_file = os.path.join(get_package_share_directory("roundabout_row"), "config", "roundabout.yaml")

    start_controller = LaunchConfiguration("start_controller")
    return LaunchDescription([
        DeclareLaunchArgument("start_controller", default_value="true"),
        Node(package="roundabout_row", executable="centroid_detector_node",
             parameters=[params_file, {"save_config_path": params_file}], output="screen"),
        Node(package="roundabout_row", executable="tape_detector_node",
             parameters=[params_file, {"save_config_path": params_file}], output="screen"),
        Node(package="roundabout_row", executable="right_of_way_node", parameters=[params_file], output="screen",
             condition=IfCondition(start_controller)),
    ])
