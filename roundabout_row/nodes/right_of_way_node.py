"""ROS2 node: runs the right-of-way controller and drives the car through /cmd_vel.

Subscribes
  /scan                    sensor_msgs/LaserScan   LD06 LiDAR
  /roundabout/centroid/entry_exit std_msgs/Float32 entry/exit-line error from centroid_detector_node
  /roundabout/centroid/ring std_msgs/Float32        roundabout-line error from centroid_detector_node
  /roundabout/yield_line   std_msgs/Float32        image row of the yield line, -1 if not seen (tape_detector_node)
  /roundabout/exit_mark    std_msgs/Float32        image row of the exit mark, -1 if not seen
  /roundabout/enable       std_msgs/Bool           hold-to-run button (only if require_enable is true)
  /roundabout/restart      std_msgs/Empty          start a new run from APPROACH
Publishes
  /cmd_vel                 geometry_msgs/Twist     angular.z = steering -1..1 (positive = right), linear.x = throttle
  /roundabout/state        std_msgs/String         state and decision, for ros2 topic echo
  /roundabout/gap_s        std_msgs/Float32        gap time to the next car, -1 when not tracking
  /roundabout/zone_busy    std_msgs/Bool
  /roundabout/lead_m       std_msgs/Float32        distance to the car ahead on the ring, -1 if none
"""
from __future__ import annotations

import csv
import math
from dataclasses import fields
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, Float32, String

from ..core import ControllerConfig, Perception, RightOfWayController, Ring, scan_to_xy
from ..core.hindsight import GapModel

IO_DEFAULTS = {
    "scan_topic": "/scan",
    "entry_exit_centroid_topic": "/roundabout/centroid/entry_exit",
    "ring_centroid_topic": "/roundabout/centroid/ring",
    "cmd_topic": "/cmd_vel",
    "yield_topic": "/roundabout/yield_line",
    "exit_topic": "/roundabout/exit_mark",
    "enable_topic": "/roundabout/enable",
    "require_enable": False,
    "rate_hz": 20.0,
    "lidar_yaw_offset_deg": 0.0,     # where the LiDAR's zero angle points, counter-clockwise from forward
    "lidar_clockwise": False,        # true if the driver counts angles clockwise
    "steering_sign": 1.0,            # flip if the car steers the wrong way
    "throttle_per_mps": 0.25,        # linear.x per m/s: calibrate on the floor (README)
    "min_throttle": 0.0,             # smallest linear.x that still moves the car
    "max_throttle": 0.4,
    "gap_model_path": "",            # JSON from tools/train_gap_model.py; empty = rule only
    "log_csv": "",                   # write every tracker estimate here (for hindsight labels)
    "stale_s": 0.5,                  # inputs older than this count as not seen
}
RING_DEFAULTS = {f.name: f.default for f in fields(Ring) if f.name not in ("a_entry", "zone")}   # angles go in degrees


class RightOfWayNode(Node):
    def __init__(self):
        super().__init__("right_of_way_node")
        for k, v in IO_DEFAULTS.items():
            self.declare_parameter(k, v)
        for f in fields(ControllerConfig):
            self.declare_parameter(f.name, f.default)
        for k, v in RING_DEFAULTS.items():
            self.declare_parameter("ring." + k, float(v))
        self.declare_parameter("ring.zone_deg", math.degrees(Ring().zone))
        self.declare_parameter("ring.a_entry_deg", math.degrees(Ring().a_entry))

        p = self.get_parameter
        cfg = ControllerConfig(**{f.name: type(f.default)(p(f.name).value) for f in fields(ControllerConfig)})
        ring = Ring(cx=p("ring.cx").value, cy=p("ring.cy").value, r_in=p("ring.r_in").value,
                    r_out=p("ring.r_out").value, a_entry=math.radians(p("ring.a_entry_deg").value),
                    zone=math.radians(p("ring.zone_deg").value))
        model = GapModel.load(p("gap_model_path").value) if p("gap_model_path").value else None
        self.ctrl = RightOfWayController(cfg, ring, model)
        self.io = {k: p(k).value for k in IO_DEFAULTS}
        self.get_logger().info(f"ring {ring}, t_clear {cfg.t_clear} s, margin {cfg.margin} s, "
                               f"gap model {'on' if model else 'off'}, observe_only {cfg.observe_only}")

        self.scan_xy = None
        self.entry_exit_centroid, self.ring_centroid = None, None
        self.yield_line, self.exit_mark = None, None
        self.stamp = {"entry_exit_centroid": -1e9, "ring_centroid": -1e9,
                      "yield": -1e9, "exit": -1e9, "enable": -1e9}
        self.enabled = False
        self.last_state = None
        self.csv = None
        if self.io["log_csv"]:
            self.csv_file = open(self.io["log_csv"], "a", newline="")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["t", "state", "phi", "omega", "speed", "gap_s", "zone_busy", "go"])

        self.create_subscription(LaserScan, self.io["scan_topic"], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Float32, self.io["entry_exit_centroid_topic"],
                                 self.on_entry_exit_centroid, 10)
        self.create_subscription(Float32, self.io["ring_centroid_topic"], self.on_ring_centroid, 10)
        self.create_subscription(Float32, self.io["yield_topic"], self.on_yield, 10)
        self.create_subscription(Float32, self.io["exit_topic"], self.on_exit, 10)
        self.create_subscription(Bool, self.io["enable_topic"], self.on_enable, 10)
        self.create_subscription(Empty, "/roundabout/restart", self.on_restart, 10)
        self.cmd_pub = self.create_publisher(Twist, self.io["cmd_topic"], 10)
        self.state_pub = self.create_publisher(String, "/roundabout/state", 10)
        self.gap_pub = self.create_publisher(Float32, "/roundabout/gap_s", 10)
        self.zone_pub = self.create_publisher(Bool, "/roundabout/zone_busy", 10)
        self.lead_pub = self.create_publisher(Float32, "/roundabout/lead_m", 10)
        self.create_timer(1.0 / self.io["rate_hz"], self.tick)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg: LaserScan) -> None:
        self.scan_xy = scan_to_xy(msg.ranges, msg.angle_min, msg.angle_increment,
                                  math.radians(self.io["lidar_yaw_offset_deg"]), self.io["lidar_clockwise"],
                                  max(msg.range_min, 0.05), msg.range_max if msg.range_max > 0 else 12.0)

    def centroid_value(self, data: float, topic: str) -> Optional[float]:
        value = float(data)
        if math.isnan(value):
            return None
        if not math.isfinite(value) or not -1.0 <= value <= 1.0:
            self.get_logger().warning(f"ignoring invalid {topic} value {value}", throttle_duration_sec=5.0)
            return None
        return value

    def on_entry_exit_centroid(self, msg: Float32) -> None:
        self.entry_exit_centroid = self.centroid_value(msg.data, "entry/exit centroid")
        self.stamp["entry_exit_centroid"] = self.now()

    def on_ring_centroid(self, msg: Float32) -> None:
        self.ring_centroid = self.centroid_value(msg.data, "ring centroid")
        self.stamp["ring_centroid"] = self.now()

    def on_yield(self, msg: Float32) -> None:
        self.yield_line, self.stamp["yield"] = (float(msg.data) if msg.data >= 0 else None), self.now()

    def on_exit(self, msg: Float32) -> None:
        self.exit_mark, self.stamp["exit"] = (float(msg.data) if msg.data >= 0 else None), self.now()

    def on_enable(self, msg: Bool) -> None:
        self.enabled, self.stamp["enable"] = bool(msg.data), self.now()

    def on_restart(self, _msg: Empty) -> None:
        self.ctrl.reset(self.now())
        self.get_logger().info("restart: APPROACH")

    def fresh(self, key: str, value):
        return value if self.now() - self.stamp[key] < self.io["stale_s"] else None

    def tick(self) -> None:
        t = self.now()
        scan, self.scan_xy = self.scan_xy, None
        enabled = (not self.io["require_enable"]) or bool(self.fresh("enable", self.enabled))
        cmd = self.ctrl.step(Perception(t=t, scan_xy=scan,
                                        entry_exit_centroid=self.fresh("entry_exit_centroid",
                                                                      self.entry_exit_centroid),
                                        ring_centroid=self.fresh("ring_centroid", self.ring_centroid),
                                        yield_line=self.fresh("yield", self.yield_line),
                                        exit_mark=self.fresh("exit", self.exit_mark), enabled=enabled))
        twist = Twist()
        twist.angular.z = float(self.io["steering_sign"] * cmd.steering)
        if cmd.speed > 0.02:
            twist.linear.x = float(min(self.io["max_throttle"],
                                       max(self.io["min_throttle"], cmd.speed * self.io["throttle_per_mps"])))
        self.cmd_pub.publish(twist)

        est = cmd.estimate if cmd.go is not None else None
        gap = est.gap_s(self.ctrl.ring) if est is not None else -1.0
        self.gap_pub.publish(Float32(data=float(gap if math.isfinite(gap) else 99.0)))
        self.zone_pub.publish(Bool(data=bool(est.zone_busy) if est is not None else False))
        self.lead_pub.publish(Float32(data=float(cmd.lead) if cmd.lead is not None else -1.0))
        decision = "" if cmd.go is None else (" GO" if cmd.go else " WAIT")
        self.state_pub.publish(String(data=f"{cmd.state}{decision} speed={cmd.speed:.2f}"
                                           + (f" stopped: {cmd.stopped_by}" if cmd.stopped_by else "")))
        if cmd.note:
            self.get_logger().info(f"{cmd.state}: {cmd.note}")
        if self.csv is not None and est is not None and scan is not None:
            self.csv.writerow([f"{t:.3f}", cmd.state, "" if est.phi is None else f"{est.phi:.4f}",
                               f"{est.omega:.4f}", f"{est.speed(self.ctrl.ring):.3f}",
                               f"{gap:.3f}" if math.isfinite(gap) else "inf", int(est.zone_busy), int(bool(cmd.go))])

    def stop(self) -> None:
        """Send a final zero command so the car does not keep its last throttle."""
        try:
            for _ in range(3):
                self.cmd_pub.publish(Twist())
        except Exception as e:  # noqa: BLE001  (context already gone)
            print(f"right_of_way_node: could not send the final stop command: {e}")
        if self.csv is not None:
            self.csv_file.close()


def main(args=None):
    try:
        # Humble and newer: keep the context alive on Ctrl-C so stop() can still publish
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)  # Foxy
    node = RightOfWayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
