from glob import glob

from setuptools import find_packages, setup

PACKAGE = "roundabout_row"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/launch", glob("launch/*.launch.py")),
        ("share/" + PACKAGE + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="MAE/ECE 148 Team 12",
    maintainer_email="lucas@viewpoints.ai",
    description="Roundabout right-of-way for the UCSD MAE/ECE 148 RoboCar",
    license="MIT",
    entry_points={
        "console_scripts": [
            "right_of_way_node = roundabout_row.nodes.right_of_way_node:main",
            "centroid_detector_node = roundabout_row.nodes.centroid_detector_node:main",
            "tape_detector_node = roundabout_row.nodes.tape_detector_node:main",
            "ring_check = roundabout_row.nodes.ring_check:main",
            "sim_bridge_node = roundabout_row.nodes.sim_bridge_node:main",
            "hardware_vesc_twist_node = roundabout_row.nodes.vesc_twist_node:main",
        ],
    },
)
