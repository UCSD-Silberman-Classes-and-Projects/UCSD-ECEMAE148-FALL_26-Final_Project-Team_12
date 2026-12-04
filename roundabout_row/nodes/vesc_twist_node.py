"""Drive the course VESC using a detected serial port."""

import rclpy
from geometry_msgs.msg import Twist
from pyvesc import VESC
from rclpy.node import Node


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
        self.vesc = VESC(serial_port, baudrate, False, True)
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
