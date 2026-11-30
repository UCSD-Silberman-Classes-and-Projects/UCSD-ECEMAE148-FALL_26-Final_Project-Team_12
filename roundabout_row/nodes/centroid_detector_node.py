"""Find separate steering-line centroids for the entry/exit road and roundabout."""
from __future__ import annotations

from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from ..core.vision import centroid_from_mask, color_masks, image_to_bgr

ENTRY_HSV_WINDOW = "Entry/exit HSV"
RING_HSV_WINDOW = "Roundabout HSV"
GEOMETRY_WINDOW = "Centroid geometry"
MASK_WINDOW = "Centroid masks"
IMAGE_WINDOW = "Centroid view"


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
        self.declare_parameter("show_gui", True)
        self.declare_parameter("save_config_path", "~/centroid_detector_tuned.yaml")

        p = lambda key: self.get_parameter(key).value  # noqa: E731
        self.cfg = {
            key: p(key) for key in (
                "entry_exit_hsv_lo", "entry_exit_hsv_hi", "ring_hsv_lo", "ring_hsv_hi",
                "camera_centerline", "crop_width", "roi_top", "roi_bottom",
                "min_row_pixels", "min_valid_rows", "mask_every_n", "show_gui", "save_config_path",
            )
        }
        self.entry_exit_pub = self.create_publisher(Float32, p("entry_exit_centroid_topic"), 10)
        self.ring_pub = self.create_publisher(Float32, p("ring_centroid_topic"), 10)
        self.entry_exit_mask_pub = self.create_publisher(Image, "/roundabout/centroid_mask/entry_exit", 1)
        self.ring_mask_pub = self.create_publisher(Image, "/roundabout/centroid_mask/ring", 1)
        self.frames = 0
        self.gui_active = bool(self.cfg["show_gui"])
        if self.gui_active:
            self._create_gui()
        self.create_subscription(Image, p("camera_topic"), self.on_image, qos_profile_sensor_data)

    @staticmethod
    def _noop(_value) -> None:
        pass

    def _create_gui(self) -> None:
        for window in (ENTRY_HSV_WINDOW, RING_HSV_WINDOW, GEOMETRY_WINDOW, MASK_WINDOW, IMAGE_WINDOW):
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)

        for window, prefix in ((ENTRY_HSV_WINDOW, "entry_exit"), (RING_HSV_WINDOW, "ring")):
            for index, channel in enumerate(("H", "S", "V")):
                upper = 179 if channel == "H" else 255
                cv2.createTrackbar(f"{channel} low", window,
                                   int(self.cfg[f"{prefix}_hsv_lo"][index]), upper, self._noop)
                cv2.createTrackbar(f"{channel} high", window,
                                   int(self.cfg[f"{prefix}_hsv_hi"][index]), upper, self._noop)

        geometry = (
            ("Camera center %", int(self.cfg["camera_centerline"] * 100), 99),
            ("Crop width %", int(self.cfg["crop_width"] * 100), 100),
            ("ROI top %", int(self.cfg["roi_top"] * 100), 98),
            ("ROI bottom %", int(self.cfg["roi_bottom"] * 100), 100),
            ("Pixels per row", int(self.cfg["min_row_pixels"]), 50),
            ("Valid rows", int(self.cfg["min_valid_rows"]), 100),
        )
        for name, value, maximum in geometry:
            cv2.createTrackbar(name, GEOMETRY_WINDOW, value, maximum, self._noop)

    def _read_gui_values(self) -> None:
        for window, prefix in ((ENTRY_HSV_WINDOW, "entry_exit"), (RING_HSV_WINDOW, "ring")):
            self.cfg[f"{prefix}_hsv_lo"] = [
                cv2.getTrackbarPos(f"{channel} low", window) for channel in ("H", "S", "V")
            ]
            self.cfg[f"{prefix}_hsv_hi"] = [
                cv2.getTrackbarPos(f"{channel} high", window) for channel in ("H", "S", "V")
            ]

        center = max(1, cv2.getTrackbarPos("Camera center %", GEOMETRY_WINDOW)) / 100.0
        crop = max(10, cv2.getTrackbarPos("Crop width %", GEOMETRY_WINDOW)) / 100.0
        top = cv2.getTrackbarPos("ROI top %", GEOMETRY_WINDOW) / 100.0
        bottom = max(1, cv2.getTrackbarPos("ROI bottom %", GEOMETRY_WINDOW)) / 100.0
        if top >= bottom:
            top = max(0.0, bottom - 0.01)
            cv2.setTrackbarPos("ROI top %", GEOMETRY_WINDOW, int(top * 100))
        self.cfg.update({
            "camera_centerline": center,
            "crop_width": crop,
            "roi_top": top,
            "roi_bottom": bottom,
            "min_row_pixels": max(1, cv2.getTrackbarPos("Pixels per row", GEOMETRY_WINDOW)),
            "min_valid_rows": max(1, cv2.getTrackbarPos("Valid rows", GEOMETRY_WINDOW)),
        })

    def _show_gui(self, bgr, entry_exit_mask, ring_mask, entry_exit, ring) -> None:
        combined = cv2.hconcat((entry_exit_mask, ring_mask))
        cv2.imshow(MASK_WINDOW, combined)

        view = bgr.copy()
        height, width = view.shape[:2]
        center_x = int(self.cfg["camera_centerline"] * width)
        half_crop = int(self.cfg["crop_width"] * width / 2.0)
        x0, x1 = max(0, center_x - half_crop), min(width - 1, center_x + half_crop)
        y0, y1 = int(height * self.cfg["roi_top"]), int(height * self.cfg["roi_bottom"])
        cv2.rectangle(view, (x0, y0), (x1, y1), (255, 255, 255), 1)
        cv2.line(view, (center_x, y0), (center_x, y1), (255, 255, 255), 1)
        for error, color, label in ((entry_exit, (0, 255, 0), "entry/exit"),
                                    (ring, (255, 0, 255), "roundabout")):
            if error is not None:
                x = int(np.clip(center_x * (1.0 + error), x0, x1))
                cv2.circle(view, (x, (y0 + y1) // 2), 6, color, -1)
                cv2.putText(view, f"{label}: {error:+.2f}", (8, 24 + 24 * (label == "roundabout")),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.imshow(IMAGE_WINDOW, view)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            self._save_gui_values()
        elif key == ord("q"):
            self.close_gui()

    def _save_gui_values(self) -> None:
        keys = (
            "entry_exit_hsv_lo", "entry_exit_hsv_hi", "ring_hsv_lo", "ring_hsv_hi",
            "camera_centerline", "crop_width", "roi_top", "roi_bottom",
            "min_row_pixels", "min_valid_rows",
        )
        path = Path(str(self.cfg["save_config_path"])).expanduser()
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("w", encoding="utf-8", newline="\n") as config_file:
                config_file.write("centroid_detector_node:\n  ros__parameters:\n")
                for key in keys:
                    value = self.cfg[key]
                    if isinstance(value, list):
                        formatted = "[" + ", ".join(str(int(item)) for item in value) + "]"
                    elif isinstance(value, float):
                        formatted = f"{value:.3f}"
                    else:
                        formatted = str(value)
                    config_file.write(f"    {key}: {formatted}\n")
        except OSError as exc:
            self.get_logger().error(f"could not save centroid tuning to {path}: {exc}")
            return

        results = self.set_parameters([Parameter(key, value=self.cfg[key]) for key in keys])
        failed = [result.reason for result in results if not result.successful]
        if failed:
            self.get_logger().error("could not update ROS parameters: " + "; ".join(failed))
        self.get_logger().info(f"saved centroid tuning to {path}; relaunch with centroid_params:={path}")

    def close_gui(self) -> None:
        if not self.gui_active:
            return
        for window in (ENTRY_HSV_WINDOW, RING_HSV_WINDOW, GEOMETRY_WINDOW, MASK_WINDOW, IMAGE_WINDOW):
            cv2.destroyWindow(window)
        self.gui_active = False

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

        if self.gui_active:
            self._read_gui_values()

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

        if self.gui_active:
            self._show_gui(bgr, entry_exit_mask, ring_mask, entry_exit, ring)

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
        node.close_gui()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
