"""ROS2 node: finds the orange yield line and the exit-mark tape in the camera image.

Subscribes /camera/color/image_raw (sensor_msgs/Image, bgr8 or rgb8).
Publishes  /roundabout/yield_line and /roundabout/exit_mark (std_msgs/Float32): the image row of the
           band's bottom edge, 0 = top and 1 = bottom, or -1 when the tape is not in view.
           /roundabout/tape_mask (sensor_msgs/Image, mono8) a few times a second, for tuning the colours.
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from ..core.vision import band_row, component_bottom_row, image_to_bgr, tape_mask


class TapeDetectorNode(Node):
    def __init__(self):
        super().__init__("tape_detector_node")
        self.declare_parameter("camera_topic", "/camera/color/image_raw")
        self.declare_parameter("yield_hsv_lo", [5, 120, 120])       # orange, OpenCV hue 0-179
        self.declare_parameter("yield_hsv_hi", [22, 255, 255])
        self.declare_parameter("exit_hsv_lo", [95, 120, 70])        # blue
        self.declare_parameter("exit_hsv_hi", [125, 255, 255])
        self.declare_parameter("min_fraction", 0.25)
        self.declare_parameter("roi_width", 0.6)
        self.declare_parameter("exit_min_area_fraction", 0.005)
        self.declare_parameter("exit_roi_width", 0.9)
        self.declare_parameter("mask_every_n", 10)
        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.cfg = {k: p(k) for k in ("yield_hsv_lo", "yield_hsv_hi", "exit_hsv_lo", "exit_hsv_hi",
                                       "min_fraction", "roi_width", "exit_min_area_fraction", "exit_roi_width",
                                       "mask_every_n")}
        self.frames = 0
        self.yield_pub = self.create_publisher(Float32, "/roundabout/yield_line", 10)
        self.exit_pub = self.create_publisher(Float32, "/roundabout/exit_mark", 10)
        self.mask_pub = self.create_publisher(Image, "/roundabout/tape_mask", 1)
        self.create_subscription(Image, p("camera_topic"), self.on_image, qos_profile_sensor_data)

    def on_image(self, msg: Image) -> None:
        try:
            bgr = image_to_bgr(bytes(msg.data), msg.height, msg.width, msg.step, msg.encoding)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        c = self.cfg
        y = band_row(bgr, c["yield_hsv_lo"], c["yield_hsv_hi"], c["min_fraction"], c["roi_width"])
        x = component_bottom_row(bgr, c["exit_hsv_lo"], c["exit_hsv_hi"],
                                 c["exit_min_area_fraction"], c["exit_roi_width"])
        self.yield_pub.publish(Float32(data=-1.0 if y is None else y))
        self.exit_pub.publish(Float32(data=-1.0 if x is None else x))
        self.frames += 1
        if c["mask_every_n"] > 0 and self.frames % c["mask_every_n"] == 0:
            mask = np.maximum(tape_mask(bgr, c["yield_hsv_lo"], c["yield_hsv_hi"]),
                              tape_mask(bgr, c["exit_hsv_lo"], c["exit_hsv_hi"]))
            out = Image(header=msg.header, height=mask.shape[0], width=mask.shape[1], encoding="mono8",
                        is_bigendian=0, step=mask.shape[1], data=mask.tobytes())
            self.mask_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = TapeDetectorNode()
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
