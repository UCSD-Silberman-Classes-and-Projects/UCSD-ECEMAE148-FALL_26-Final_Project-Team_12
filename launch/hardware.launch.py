"""Launch the Oak-D camera, LD06 LiDAR and VESC only.

Start the roundabout application separately, in a second terminal:

    ros2 launch roundabout_row hardware.launch.py
    ros2 launch roundabout_row roundabout.launch.py

USB serial devices are selected at launch. If more than one device could match,
pass lidar_port:=/dev/... or vesc_port:=/dev/... rather than risking the wrong port.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from roundabout_row.serial_port import resolve_serial_port


def _start_hardware(context):
    lidar_port = resolve_serial_port("lidar", LaunchConfiguration("lidar_port").perform(context))
    vesc_port = resolve_serial_port("vesc", LaunchConfiguration("vesc_port").perform(context))
    vesc_config = os.path.join(
        get_package_share_directory("ucsd_robocar_lane_detection2_pkg"),
        "config",
        "ros_racer_calibration.yaml",
    )

    return [
        LogInfo(msg="Using LD06 LiDAR serial port: {}".format(lidar_port)),
        LogInfo(msg="Using VESC serial port: {}".format(vesc_port)),
        Node(package="multi_cam", executable="cams", output="screen"),
        Node(
            package="ldlidar",
            executable="ldlidar",
            name="ldlidar",
            parameters=[{
                "serial_port": lidar_port,
                "topic_name": "scan",
                "lidar_frame": "laser",
            }],
            output="screen",
        ),
        Node(
            package="roundabout_row",
            executable="hardware_vesc_twist_node",
            parameters=[vesc_config, {"serial_port": vesc_port}],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "lidar_port",
            default_value="auto",
            description="LD06 serial device path, or auto to detect the USB LiDAR",
        ),
        DeclareLaunchArgument(
            "vesc_port",
            default_value="auto",
            description="VESC serial device path, or auto to detect the USB VESC",
        ),
        OpaqueFunction(function=_start_hardware),
    ])
