import math
import time

import rclpy

from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Range


DIRECTIONS = ["front", "rear", "left", "right"]


class ObstacleAvoidance(Node):

    def __init__(self):

        super().__init__("obstacle_avoidance")

        # =========================
        # Parameters
        # =========================

        self.declare_parameter(
            "avoidance_distance",
            0.35
        )

        self.declare_parameter(
            "sensor_timeout",
            0.50
        )

        self.distances = {
            direction: None
            for direction in DIRECTIONS
        }

        self.sensor_times = {
            direction: 0.0
            for direction in DIRECTIONS
        }

        self.avoid_side = None
        self.last_command = None

        # =========================
        # Command publisher
        # =========================

        self.command_pub = self.create_publisher(
            String,
            "/virabot/motor_cmd",
            10
        )

        # =========================
        # Sensor subscribers
        # =========================

        self.sensor_subs = []

        for direction in DIRECTIONS:

            sub = self.create_subscription(
                Range,
                f"/virabot/sensors/{direction}",
                lambda msg, d=direction:
                    self.sensor_callback(msg, d),
                10
            )

            self.sensor_subs.append(sub)

        # 10 Hz decision loop
        self.timer = self.create_timer(
            0.10,
            self.avoidance_loop
        )

        self.get_logger().info(
            "ViraBot Obstacle Avoidance Started"
        )

    # =============================
    # Receive sensor measurements
    # =============================

    def sensor_callback(self, msg, direction):

        distance = float(msg.range)

        if (
            not math.isfinite(distance)
            or distance < 0
            or distance > 2.001
        ):
            self.distances[direction] = None
            return

        self.distances[direction] = distance

        self.sensor_times[direction] = (
            time.monotonic()
        )

    # =============================
    # Check sensor availability
    # =============================

    def sensors_ready(self):

        now = time.monotonic()

        timeout = self.get_parameter(
            "sensor_timeout"
        ).value

        for direction in DIRECTIONS:

            if self.distances[direction] is None:
                return False

            if (
                now - self.sensor_times[direction]
                > timeout
            ):
                return False

        return True

    # =============================
    # Decision algorithm
    # =============================

    def select_command(self):

        if not self.sensors_ready():

            self.avoid_side = None
            return "stop"

        distance_limit = self.get_parameter(
            "avoidance_distance"
        ).value

        front = self.distances["front"]
        rear = self.distances["rear"]
        left = self.distances["left"]
        right = self.distances["right"]

        # Move forward when path is clear
        if front > distance_limit + 0.10:

            self.avoid_side = None
            return "forward"

        if (
            front > distance_limit
            and self.avoid_side is None
        ):
            return "forward"

        # Continue an existing avoidance
        # direction to reduce oscillation

        if (
            self.avoid_side == "left"
            and left > distance_limit
        ):
            return "strafe_left"

        if (
            self.avoid_side == "right"
            and right > distance_limit
        ):
            return "strafe_right"

        # Choose the side with more space
        if (
            left > distance_limit
            and left >= right
        ):
            self.avoid_side = "left"
            return "strafe_left"

        if right > distance_limit:

            self.avoid_side = "right"
            return "strafe_right"

        # No clear sideways path
        self.avoid_side = None

        if rear > distance_limit:
            return "backward"

        # Surrounded by obstacles
        return "stop"

    # =============================
    # Main decision loop
    # =============================

    def avoidance_loop(self):

        command = self.select_command()

        msg = String()
        msg.data = command

        self.command_pub.publish(msg)

        if command != self.last_command:

            self.get_logger().info(
                f"Autonomous decision: {command}"
            )

            self.last_command = command


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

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
