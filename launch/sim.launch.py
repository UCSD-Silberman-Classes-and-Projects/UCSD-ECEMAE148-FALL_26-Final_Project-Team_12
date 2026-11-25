"""No car needed: the simulated track drives the real right-of-way node over ROS topics.

    ros2 launch roundabout_row sim.launch.py
    ros2 topic echo /roundabout/state
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("roundabout_row")
    car = os.path.join(share, "config", "roundabout.yaml")
    sim = os.path.join(share, "config", "sim.yaml")
    return LaunchDescription([
        Node(package="roundabout_row", executable="sim_bridge_node", parameters=[sim], output="screen"),
        Node(package="roundabout_row", executable="right_of_way_node", parameters=[car, sim], output="screen"),
    ])
