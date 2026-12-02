"""Open both camera detector GUIs without starting the right-of-way controller."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package_share = get_package_share_directory("roundabout_row")
    roundabout_launch = os.path.join(package_share, "launch", "roundabout.launch.py")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(roundabout_launch),
            launch_arguments={"start_controller": "false"}.items(),
        ),
    ])
