"""Check the LiDAR setup before trusting it: prints what the car sees, twice a second.

Park the RoboCar at the yield line and put the human car on the lane at known spots:
  - straight across the ring (12 o'clock as seen from the car): remaining angle about 180 degrees
  - on your left (9 o'clock, coming toward you): about 90 degrees
  - on your right (3 o'clock, just passed you): about 270 degrees
If the numbers are mirrored, set lidar_clockwise; if they are rotated, fix lidar_yaw_offset_deg.
Use the same parameter file as the right-of-way node:
  ros2 run roundabout_row ring_check --ros-args --params-file config/roundabout.yaml
"""
from __future__ import annotations

import math
from dataclasses import fields

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from ..core import Ring, front_clearance, remaining_angles, scan_to_xy


class RingCheck(Node):
    def __init__(self):
        super().__init__("right_of_way_node")      # same name, so the shared params file applies
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("lidar_yaw_offset_deg", 0.0)
        self.declare_parameter("lidar_clockwise", False)
        for f in fields(Ring):
            if f.name not in ("a_entry", "zone"):
                self.declare_parameter("ring." + f.name, float(f.default))
        self.declare_parameter("ring.zone_deg", math.degrees(Ring().zone))
        self.declare_parameter("ring.a_entry_deg", math.degrees(Ring().a_entry))
        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.ring = Ring(cx=p("ring.cx"), cy=p("ring.cy"), r_in=p("ring.r_in"), r_out=p("ring.r_out"),
                         a_entry=math.radians(p("ring.a_entry_deg")), zone=math.radians(p("ring.zone_deg")))
        self.offset, self.cw = math.radians(p("lidar_yaw_offset_deg")), p("lidar_clockwise")
        self.xy = None
        self.create_subscription(LaserScan, p("scan_topic"), self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.5, self.report)
        self.get_logger().info(f"checking against {self.ring}")

    def on_scan(self, msg: LaserScan) -> None:
        self.xy = scan_to_xy(msg.ranges, msg.angle_min, msg.angle_increment, self.offset, self.cw)

    def report(self) -> None:
        if self.xy is None:
            self.get_logger().warn("no /scan yet")
            return
        xy = self.xy
        phis = remaining_angles(xy, self.ring)
        front = front_clearance(xy)
        nearest = xy[np.argmin(np.hypot(xy[:, 0], xy[:, 1]))] if len(xy) else None
        parts = [f"{len(xy)} points"]
        if nearest is not None:
            parts.append(f"nearest point x={nearest[0]:+.2f} y={nearest[1]:+.2f} m (x forward, y left)")
        parts.append("cars in the lane: " + (", ".join(f"{math.degrees(p):.0f} deg" for p in phis) or "none"))
        parts.append(f"front clearance {front:.2f} m" if front is not None else "front clear")
        self.get_logger().info(" | ".join(parts))


def main(args=None):
    rclpy.init(args=args)
    node = RingCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
