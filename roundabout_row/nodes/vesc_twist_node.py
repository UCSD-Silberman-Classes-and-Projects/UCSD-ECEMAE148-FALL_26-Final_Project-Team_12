"""Drive the course VESC using a detected serial port."""

import time

import rclpy
from geometry_msgs.msg import Twist
from pyvesc import VESC
from pyvesc.VESC.messages import GetVersion
from pyvesc.protocol.interface import decode, encode_request
from rclpy.node import Node


def _safe_firmware_version(vesc_obj):
    """Read FW version without racing pyvesc's heartbeat thread.

    Stock pyvesc returns the string "None" on this car's FW 6.5, which crashes
    init with ValueError: invalid literal for int() with base 10: 'None'.
    """
    try:
        ser = vesc_obj.serial_port
        ser.reset_input_buffer()
        ser.write(encode_request(GetVersion()))
        ser.flush()
        time.sleep(0.15)
        raw = ser.read(64)
        if not raw:
            return "6.5"
        response, _consumed = decode(raw)
        version = str(response)
        if not version or version == "None":
            return "6.5"
        return version
    except Exception:
        return "6.5"


class VescTwistNode(Node):
    def __init__(self):
        super().__init__("vesc_twist_node")
        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("max_potential_rpm", 20000)
        self.declare_parameter("steering_polarity", 1)
        self.declare_parameter("throttle_polarity", 1)
        self.declare_parameter("max_right_steering", 0.8)
        self.declare_parameter("straight_steering", 0.5)
        self.declare_parameter("max_left_steering", 0.1)
        self.declare_parameter("zero_throttle", -0.032)
        self.declare_parameter("max_throttle", 0.382)
        self.declare_parameter("min_throttle", 0.322)

        serial_port = self.get_parameter("serial_port").value
        baudrate = self.get_parameter("baudrate").value
        self.max_rpm = int(
            self.get_parameter("max_throttle").value
            * self.get_parameter("max_potential_rpm").value
        )
        self.steering_polarity = self.get_parameter("steering_polarity").value
        self.throttle_polarity = self.get_parameter("throttle_polarity").value
        max_right = self.get_parameter("max_right_steering").value
        straight = self.get_parameter("straight_steering").value
        max_left = self.get_parameter("max_left_steering").value

        self.max_right_steering = self._remap(max_right)
        self.steering_offset = self._remap(straight) - 0.5
        self.max_left_steering = self._remap(max_left)
        self.get_logger().info("Connecting to VESC on {}".format(serial_port))
        # pyvesc signature is (serial_port, has_sensor, start_heartbeat, baudrate,
        # timeout); pass by keyword and defer the heartbeat so the FW handshake
        # does not race it.
        VESC.get_firmware_version = lambda self: _safe_firmware_version(self)
        self.vesc = VESC(
            serial_port,
            has_sensor=False,
            start_heartbeat=False,
            baudrate=baudrate,
            timeout=0.5,
        )
        self.get_logger().info(
            "VESC firmware {}".format(self.vesc.get_firmware_version())
        )
        self.vesc.start_heartbeat()
        self.vesc.set_rpm(0)
        self.subscription = self.create_subscription(Twist, "/cmd_vel", self._command, 10)
        self.get_logger().info("VESC connected")

    @staticmethod
    def _remap(value):
        return (value + 1.0) / 2.0

    def _command(self, message):
        steering = self.steering_offset + self._remap(message.angular.z)
        rpm = int(self.max_rpm * message.linear.x)
        self.vesc.set_rpm(self.throttle_polarity * rpm)
        self.vesc.set_servo(self.steering_polarity * steering)

    def stop(self):
        if hasattr(self, "vesc"):
            self.vesc.set_rpm(0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VescTwistNode()
        rclpy.spin(node)
    finally:
        try:
            if node is not None:
                node.stop()
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
