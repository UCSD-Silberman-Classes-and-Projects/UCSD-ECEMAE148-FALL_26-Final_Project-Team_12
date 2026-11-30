"""Find separate steering-line centroids for the entry/exit road and roundabout."""
from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from ..core.vision import centroid_from_mask, color_masks, image_to_bgr


class CentroidDetectorNode(Node):
    def __init__(self):
        super().__init__("centroid_detector_node")
        self.declare_parameter("camera_topic", "/camera/color/image_raw")
        self.declare_parameter("entry_exit_centroid_topic", "/roundabout/centroid/entry_exit")
        self.declare_parameter("ring_centroid_topic", "/roundabout/centroid/ring")
        self.declare_parameter("entry_exit_hsv_lo", [40, 100, 70])
        self.declare_parameter("entry_exit_hsv_hi", [85, 255, 255])
        self.declare_parameter("ring_hsv_lo", [140, 100, 70])
        self.declare_parameter("ring_hsv_hi", [170, 255, 255])
        self.declare_parameter("camera_centerline", 0.55)
        self.declare_parameter("crop_width", 0.7)
        self.declare_parameter("roi_top", 0.5)
        self.declare_parameter("roi_bottom", 0.9)
        self.declare_parameter("min_row_pixels", 3)
        self.declare_parameter("min_valid_rows", 5)
        self.declare_parameter("mask_every_n", 10)

        p = lambda key: self.get_parameter(key).value  # noqa: E731
        self.cfg = {
            key: p(key) for key in (
                "entry_exit_hsv_lo", "entry_exit_hsv_hi", "ring_hsv_lo", "ring_hsv_hi",
                "camera_centerline", "crop_width", "roi_top", "roi_bottom",
                "min_row_pixels", "min_valid_rows", "mask_every_n",
            )
        }
        self.entry_exit_pub = self.create_publisher(Float32, p("entry_exit_centroid_topic"), 10)
        self.ring_pub = self.create_publisher(Float32, p("ring_centroid_topic"), 10)
        self.entry_exit_mask_pub = self.create_publisher(Image, "/roundabout/centroid_mask/entry_exit", 1)
        self.ring_mask_pub = self.create_publisher(Image, "/roundabout/centroid_mask/ring", 1)
        self.frames = 0
        self.create_subscription(Image, p("camera_topic"), self.on_image, qos_profile_sensor_data)

    def _publish_centroids(self, entry_exit: Optional[float], ring: Optional[float]) -> None:
        self.entry_exit_pub.publish(Float32(data=float("nan") if entry_exit is None else entry_exit))
        self.ring_pub.publish(Float32(data=float("nan") if ring is None else ring))

    def on_image(self, msg: Image) -> None:
        try:
            bgr = image_to_bgr(bytes(msg.data), msg.height, msg.width, msg.step, msg.encoding)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            self._publish_centroids(None, None)
            return

        c = self.cfg
        entry_exit_mask, ring_mask = color_masks(
            bgr,
            ((c["entry_exit_hsv_lo"], c["entry_exit_hsv_hi"]),
             (c["ring_hsv_lo"], c["ring_hsv_hi"])),
        )
        geometry = (c["camera_centerline"], c["crop_width"], c["roi_top"], c["roi_bottom"],
                    c["min_row_pixels"], c["min_valid_rows"])
        entry_exit = centroid_from_mask(entry_exit_mask, *geometry)
        ring = centroid_from_mask(ring_mask, *geometry)
        self._publish_centroids(entry_exit, ring)

        self.frames += 1
        if c["mask_every_n"] > 0 and self.frames % c["mask_every_n"] == 0:
            for mask, publisher in ((entry_exit_mask, self.entry_exit_mask_pub),
                                    (ring_mask, self.ring_mask_pub)):
                out = Image(header=msg.header, height=mask.shape[0], width=mask.shape[1], encoding="mono8",
                            is_bigendian=0, step=mask.shape[1], data=mask.tobytes())
                publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CentroidDetectorNode()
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
