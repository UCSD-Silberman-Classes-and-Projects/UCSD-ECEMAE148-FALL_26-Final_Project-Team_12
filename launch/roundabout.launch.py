"""On the car: start the right-of-way node and both camera detectors.

The course's camera, LD06 LiDAR and vesc_twist_node must already be running.
The centroid detector in this package replaces lane_detection_node; do not start lane_guidance_node,
which would also publish /cmd_vel.

    ros2 launch roundabout_row roundabout.launch.py
    ros2 launch roundabout_row roundabout.launch.py params:=/path/to/my_track.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory("roundabout_row"), "config", "roundabout.yaml")
    params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=default),
        Node(package="roundabout_row", executable="centroid_detector_node", parameters=[params], output="screen"),
        Node(package="roundabout_row", executable="tape_detector_node", parameters=[params], output="screen"),
        Node(package="roundabout_row", executable="right_of_way_node", parameters=[params], output="screen"),
    ])
