"""ROS2 node: finds the orange yield line and the exit-mark tape in the camera image.

Subscribes /camera/color/image_raw_0 by default (sensor_msgs/Image, bgr8 or rgb8).
Publishes  /roundabout/yield_line and /roundabout/exit_mark (std_msgs/Float32): the image row of the
           band's bottom edge, 0 = top and 1 = bottom, or -1 when the tape is not in view.
           /roundabout/tape_mask (sensor_msgs/Image, mono8) a few times a second, for tuning the colours.

When show_gui is enabled, OpenCV windows provide live HSV and geometry trackbars. Press s to save
the current tape settings, or q to close the windows while leaving the node running.
"""
from __future__ import annotations

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from ..config_io import update_ros_parameters_file
from ..core.vision import band_row, color_masks, component_bottom_row, image_to_bgr

YIELD_HSV_WINDOW = "Yield tape HSV"
EXIT_HSV_WINDOW = "Exit tape HSV"
GEOMETRY_WINDOW = "Tape detection geometry"
MASK_WINDOW = "Tape masks"
IMAGE_WINDOW = "Tape detector view"


class TapeDetectorNode(Node):
    def __init__(self):
        super().__init__("tape_detector_node")
        self.declare_parameter("camera_topic", "/camera/color/image_raw_0")
        self.declare_parameter("yield_hsv_lo", [5, 120, 120])       # orange, OpenCV hue 0-179
        self.declare_parameter("yield_hsv_hi", [22, 255, 255])
        self.declare_parameter("exit_hsv_lo", [95, 120, 70])        # blue
        self.declare_parameter("exit_hsv_hi", [125, 255, 255])
        self.declare_parameter("min_fraction", 0.25)
        self.declare_parameter("roi_width", 0.6)
        self.declare_parameter("exit_min_area_fraction", 0.005)
        self.declare_parameter("exit_roi_width", 0.9)
        self.declare_parameter("mask_every_n", 10)
        self.declare_parameter("show_gui", True)
        self.declare_parameter("save_config_path", "config/roundabout.yaml")
        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.cfg = {k: p(k) for k in ("yield_hsv_lo", "yield_hsv_hi", "exit_hsv_lo", "exit_hsv_hi",
                                       "min_fraction", "roi_width", "exit_min_area_fraction", "exit_roi_width",
                                       "mask_every_n", "show_gui", "save_config_path")}
        self.frames = 0
        self.gui_active = bool(self.cfg["show_gui"])
        if self.gui_active:
            self._create_gui()
        self.yield_pub = self.create_publisher(Float32, "/roundabout/yield_line", 10)
        self.exit_pub = self.create_publisher(Float32, "/roundabout/exit_mark", 10)
        self.mask_pub = self.create_publisher(Image, "/roundabout/tape_mask", 1)
        self.create_subscription(Image, p("camera_topic"), self.on_image, qos_profile_sensor_data)

    @staticmethod
    def _noop(_value) -> None:
        pass

    def _create_gui(self) -> None:
        for window in (YIELD_HSV_WINDOW, EXIT_HSV_WINDOW, GEOMETRY_WINDOW, MASK_WINDOW, IMAGE_WINDOW):
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)

        for window, prefix in ((YIELD_HSV_WINDOW, "yield"), (EXIT_HSV_WINDOW, "exit")):
            for index, channel in enumerate(("H", "S", "V")):
                upper = 179 if channel == "H" else 255
                cv2.createTrackbar(f"{channel} low", window,
                                   int(self.cfg[f"{prefix}_hsv_lo"][index]), upper, self._noop)
                cv2.createTrackbar(f"{channel} high", window,
                                   int(self.cfg[f"{prefix}_hsv_hi"][index]), upper, self._noop)

        geometry = (
            ("Yield row coverage %", int(self.cfg["min_fraction"] * 100), 100),
            ("Yield ROI width %", int(self.cfg["roi_width"] * 100), 100),
            ("Exit area (0.1%)", int(self.cfg["exit_min_area_fraction"] * 1000), 1000),
            ("Exit ROI width %", int(self.cfg["exit_roi_width"] * 100), 100),
        )
        for name, value, maximum in geometry:
            cv2.createTrackbar(name, GEOMETRY_WINDOW, value, maximum, self._noop)

    def _read_gui_values(self) -> None:
        for window, prefix in ((YIELD_HSV_WINDOW, "yield"), (EXIT_HSV_WINDOW, "exit")):
            self.cfg[f"{prefix}_hsv_lo"] = [
                cv2.getTrackbarPos(f"{channel} low", window) for channel in ("H", "S", "V")
            ]
            self.cfg[f"{prefix}_hsv_hi"] = [
                cv2.getTrackbarPos(f"{channel} high", window) for channel in ("H", "S", "V")
            ]

        self.cfg.update({
            "min_fraction": max(1, cv2.getTrackbarPos("Yield row coverage %", GEOMETRY_WINDOW)) / 100.0,
            "roi_width": max(10, cv2.getTrackbarPos("Yield ROI width %", GEOMETRY_WINDOW)) / 100.0,
            "exit_min_area_fraction": max(
                1, cv2.getTrackbarPos("Exit area (0.1%)", GEOMETRY_WINDOW)
            ) / 1000.0,
            "exit_roi_width": max(10, cv2.getTrackbarPos("Exit ROI width %", GEOMETRY_WINDOW)) / 100.0,
        })

    def _show_gui(self, bgr, yield_mask, exit_mask, yield_row, exit_row) -> None:
        masks = cv2.hconcat((yield_mask, exit_mask))
        _, width = yield_mask.shape
        cv2.putText(masks, "yield", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 255, 2)
        cv2.putText(masks, "exit", (width + 8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 255, 2)
        cv2.imshow(MASK_WINDOW, masks)

        view = bgr.copy()
        height, width = view.shape[:2]
        for roi_width, color in ((self.cfg["roi_width"], (0, 165, 255)),
                                 (self.cfg["exit_roi_width"], (255, 0, 0))):
            x0 = int(width * (1 - roi_width) / 2)
            x1 = int(width * (1 + roi_width) / 2)
            cv2.rectangle(view, (x0, 0), (x1, height - 1), color, 1)
        for row, color, label in ((yield_row, (0, 165, 255), "yield"),
                                  (exit_row, (255, 0, 0), "exit")):
            if row is not None:
                y = min(height - 1, max(0, int(row * height) - 1))
                cv2.line(view, (0, y), (width - 1, y), color, 2)
                cv2.putText(view, f"{label}: {row:.2f}", (8, 24 + 24 * (label == "exit")),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.imshow(IMAGE_WINDOW, view)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            self._save_gui_values()
        elif key == ord("q"):
            self.close_gui()

    def _save_gui_values(self) -> None:
        keys = (
            "yield_hsv_lo", "yield_hsv_hi", "exit_hsv_lo", "exit_hsv_hi",
            "min_fraction", "roi_width", "exit_min_area_fraction", "exit_roi_width",
        )
        try:
            path = str(self.cfg["save_config_path"])
            update_ros_parameters_file(path, "tape_detector_node", {key: self.cfg[key] for key in keys})
        except (OSError, ValueError) as exc:
            self.get_logger().error(f"could not save tape tuning to {self.cfg['save_config_path']}: {exc}")
            return

        results = self.set_parameters([Parameter(key, value=self.cfg[key]) for key in keys])
        failed = [result.reason for result in results if not result.successful]
        if failed:
            self.get_logger().error("could not update ROS parameters: " + "; ".join(failed))
        self.get_logger().info(f"saved tape tuning to {path}")

    def close_gui(self) -> None:
        if not self.gui_active:
            return
        for window in (YIELD_HSV_WINDOW, EXIT_HSV_WINDOW, GEOMETRY_WINDOW, MASK_WINDOW, IMAGE_WINDOW):
            cv2.destroyWindow(window)
        self.gui_active = False

    def on_image(self, msg: Image) -> None:
        try:
            bgr = image_to_bgr(bytes(msg.data), msg.height, msg.width, msg.step, msg.encoding)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        if self.gui_active:
            self._read_gui_values()

        c = self.cfg
        y = band_row(bgr, c["yield_hsv_lo"], c["yield_hsv_hi"], c["min_fraction"], c["roi_width"])
        x = component_bottom_row(bgr, c["exit_hsv_lo"], c["exit_hsv_hi"],
                                 c["exit_min_area_fraction"], c["exit_roi_width"])
        self.yield_pub.publish(Float32(data=-1.0 if y is None else y))
        self.exit_pub.publish(Float32(data=-1.0 if x is None else x))

        yield_mask, exit_mask = color_masks(
            bgr, ((c["yield_hsv_lo"], c["yield_hsv_hi"]), (c["exit_hsv_lo"], c["exit_hsv_hi"]))
        )
        if self.gui_active:
            self._show_gui(bgr, yield_mask, exit_mask, y, x)

        self.frames += 1
        if c["mask_every_n"] > 0 and self.frames % c["mask_every_n"] == 0:
            mask = np.maximum(yield_mask, exit_mask)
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
        node.close_gui()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
