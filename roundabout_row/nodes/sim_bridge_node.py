"""ROS2 node: stands in for the track, the sensors and the motors, so the real nodes can run with no car.

Publishes the topics the car's sensors would (/scan, /centroid, /roundabout/yield_line,
/roundabout/exit_mark) from the scenario world, and moves the simulated RoboCar at the speed
commanded on /cmd_vel. Run it with sim.launch.py. Change the human car's speed live with
  ros2 topic pub --once /sim/human_speed std_msgs/msg/Float32 "{data: 1.6}"
and switch to the random driver with a negative value.
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, Float32, String

from ..sim.world import World

PHYSICS_HZ = 120


class SimBridge(Node):
    def __init__(self):
        super().__init__("sim_bridge_node")
        self.declare_parameter("exit", "left")
        self.declare_parameter("driver", "random")
        self.declare_parameter("human_speed", 1.0)
        self.declare_parameter("throttle_per_mps", 0.25)     # must match right_of_way_node
        self.declare_parameter("seed", 0)
        p = lambda k: self.get_parameter(k).value  # noqa: E731
        self.world = World(exit_name=p("exit"), seed=p("seed"))
        self.world.human.random = p("driver") == "random"
        self.world.human.target = float(p("human_speed"))
        self.k = float(p("throttle_per_mps"))
        self.speed_cmd = 0.0
        self.done = False
        self.ticks = 0
        self.n_events = 0

        self.scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self.centroid_pub = self.create_publisher(Float32, "/centroid", 10)
        self.yield_pub = self.create_publisher(Float32, "/roundabout/yield_line", 10)
        self.exit_pub = self.create_publisher(Float32, "/roundabout/exit_mark", 10)
        self.restart_pub = self.create_publisher(Empty, "/roundabout/restart", 10)
        self.stats_pub = self.create_publisher(String, "/sim/stats", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(String, "/roundabout/state", self.on_state, 10)
        self.create_subscription(Float32, "/sim/human_speed", self.on_human, 10)
        self.create_timer(1.0 / 60, self.tick)                 # two physics steps per callback
        self.create_timer(5.0, self.report)

    def on_cmd(self, msg: Twist) -> None:
        self.speed_cmd = max(0.0, msg.linear.x / self.k)

    def on_state(self, msg: String) -> None:
        self.done = msg.data.startswith("DONE")

    def on_human(self, msg: Float32) -> None:
        self.world.human.random = msg.data < 0
        if msg.data >= 0:
            self.world.human.target = float(msg.data)

    def tick(self) -> None:
        w = self.world
        for _ in range(2):
            self.ticks += 1
            if w.step(1.0 / PHYSICS_HZ, self.speed_cmd, controller_done=self.done):
                self.done = False
                self.speed_cmd = 0.0
                self.restart_pub.publish(Empty())
        if self.ticks % 6 == 0:                                # 20 Hz camera-side topics
            self.centroid_pub.publish(Float32(data=0.0))
            y, x = w.yield_line_row(), w.exit_mark_row()
            self.yield_pub.publish(Float32(data=-1.0 if y is None or w.respawn_at else y))
            self.exit_pub.publish(Float32(data=-1.0 if x is None or w.respawn_at else x))
        if self.ticks % 12 == 0:                               # 10 Hz LiDAR
            ranges, a0, inc = w.scan()
            msg = LaserScan()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "laser"
            msg.angle_min, msg.angle_increment = float(a0), float(inc)
            msg.angle_max = float(a0 + inc * (len(ranges) - 1))
            msg.scan_time, msg.time_increment = 0.1, 0.0
            msg.range_min, msg.range_max = 0.05, 12.0
            msg.ranges = [float(r) for r in ranges]
            self.scan_pub.publish(msg)
        for line in w.events[self.n_events:]:
            self.get_logger().warn(line)
        self.n_events = len(w.events)

    def report(self) -> None:
        s = self.world.stats
        text = (f"t={self.world.t:.0f}s entries={s.entries} collisions={s.collisions} "
                f"made_human_brake={s.violations} stuck={s.stuck}")
        self.stats_pub.publish(String(data=text))
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = SimBridge()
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
