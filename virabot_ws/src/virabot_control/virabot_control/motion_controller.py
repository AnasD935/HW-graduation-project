import math
import time

import rclpy

from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Range


DIRECTIONS = ["front", "rear", "left", "right"]

# Required sensor clearance for each movement
MOVEMENT_SENSORS = {
    "forward": ["front"],
    "backward": ["rear"],
    "strafe_left": ["left"],
    "strafe_right": ["right"],

    "forward_left": ["front", "left"],
    "forward_right": ["front", "right"],

    "backward_left": ["rear", "left"],
    "backward_right": ["rear", "right"],

    "left": DIRECTIONS,
    "right": DIRECTIONS,

    "stop": []
}

ARM_COMMANDS = {
    "arm_up",
    "arm_down",
    "arm_stop"
}


class MotionController(Node):

    def __init__(self):

        super().__init__("motion_controller")

        # =========================
        # Parameters
        # =========================

        self.declare_parameter("stop_distance", 0.20)
        self.declare_parameter("sensor_timeout", 0.50)
        self.declare_parameter("manual_timeout", 2.0)
        self.declare_parameter("auto_timeout", 0.50)

        self.mode = "manual"

        self.manual_command = "stop"
        self.auto_command = "stop"

        self.manual_time = 0.0
        self.auto_time = 0.0

        self.arm_active = False
        self.arm_time = 0.0

        self.distances = {
            direction: None
            for direction in DIRECTIONS
        }

        self.sensor_times = {
            direction: 0.0
            for direction in DIRECTIONS
        }

        # =========================
        # Publishers
        # =========================

        self.motor_pub = self.create_publisher(
            String,
            "/virabot/motor_cmd",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/virabot/status",
            10
        )

        # =========================
        # Command subscribers
        # =========================

        self.manual_sub = self.create_subscription(
            String,
            "/virabot/cmd",
            self.manual_callback,
            10
        )

        self.auto_sub = self.create_subscription(
            String,
            "/virabot/auto_cmd",
            self.auto_callback,
            10
        )

        self.mode_sub = self.create_subscription(
            String,
            "/virabot/mode",
            self.mode_callback,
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

        # 20 Hz control loop
        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.last_status = None

        self.get_logger().info(
            "ViraBot Motion Controller Started"
        )

        self.get_logger().info(
            "Default mode: MANUAL"
        )

    # =============================
    # Receive sensor data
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
    # Manual commands
    # =============================

    def manual_callback(self, msg):

        command = msg.data.strip().lower()

        # Stop always overrides automatic mode
        if command == "stop":

            self.mode = "manual"
            self.manual_command = "stop"
            self.auto_command = "stop"

            self.publish_command("stop")
            self.publish_command("arm_stop")

            self.arm_active = False
            return

        if command == "arm_stop":

            self.publish_command("arm_stop")
            self.arm_active = False
            return

        if self.mode != "manual":
            return

        if command in ARM_COMMANDS:

            self.publish_command(command)

            self.arm_active = True
            self.arm_time = time.monotonic()

        elif command in MOVEMENT_SENSORS:

            self.manual_command = command
            self.manual_time = time.monotonic()

        else:

            self.get_logger().warning(
                f"Invalid command: {command}"
            )

    # =============================
    # Autonomous commands
    # =============================

    def auto_callback(self, msg):

        command = msg.data.strip().lower()

        if (
            self.mode == "auto"
            and command in MOVEMENT_SENSORS
        ):
            self.auto_command = command
            self.auto_time = time.monotonic()

    # =============================
    # Operating mode
    # =============================

    def mode_callback(self, msg):

        mode = msg.data.strip().lower()

        if mode not in ["manual", "auto"]:
            return

        if mode == self.mode:
            return

        self.mode = mode

        self.manual_command = "stop"
        self.auto_command = "stop"

        self.manual_time = 0.0
        self.auto_time = 0.0

        self.publish_command("stop")
        self.publish_command("arm_stop")

        self.arm_active = False

        self.get_logger().info(
            f"Mode changed to: {self.mode}"
        )

    # =============================
    # Sensor freshness
    # =============================

    def sensors_ready(self):

        now = time.monotonic()

        timeout = self.get_parameter(
            "sensor_timeout"
        ).value

        for direction in DIRECTIONS:

            if self.distances[direction] is None:
                return False

            age = (
                now - self.sensor_times[direction]
            )

            if age > timeout:
                return False

        return True

    # =============================
    # Safety filtering
    # =============================

    def check_safety(self, command):

        if command == "stop":
            return "stop", "STOPPED"

        if not self.sensors_ready():
            return "stop", "SENSOR_TIMEOUT"

        stop_distance = self.get_parameter(
            "stop_distance"
        ).value

        required_sensors = MOVEMENT_SENSORS.get(
            command, DIRECTIONS
        )

        for direction in required_sensors:

            distance = self.distances[direction]

            if distance <= stop_distance:

                return (
                    "stop",
                    f"BLOCKED_{direction.upper()}"
                )

        return command, "MOVING"

    # =============================
    # Publish approved command
    # =============================

    def publish_command(self, command):

        msg = String()
        msg.data = command

        self.motor_pub.publish(msg)

    def publish_status(self, status):

        message = (
            f"{self.mode.upper()} | {status}"
        )

        msg = String()
        msg.data = message

        self.status_pub.publish(msg)

        if message != self.last_status:

            self.get_logger().info(message)
            self.last_status = message

    # =============================
    # Main control loop
    # =============================

    def control_loop(self):

        now = time.monotonic()

        manual_timeout = self.get_parameter(
            "manual_timeout"
        ).value

        auto_timeout = self.get_parameter(
            "auto_timeout"
        ).value

        # Arm command timeout
        if self.arm_active:

            if now - self.arm_time > manual_timeout:

                self.publish_command("arm_stop")
                self.arm_active = False

        # Select movement source
        if self.mode == "manual":

            command = self.manual_command

            if now - self.manual_time > manual_timeout:

                command = "stop"
                self.manual_command = "stop"

        else:

            command = self.auto_command

            if now - self.auto_time > auto_timeout:

                command = "stop"
                self.auto_command = "stop"

        # Apply safety checks
        safe_command, status = self.check_safety(
            command
        )

        # Send final command to robot
        self.publish_command(safe_command)

        self.publish_status(status)


def main(args=None):

    rclpy.init(args=args)

    node = MotionController()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            node.publish_command("stop")
            node.publish_command("arm_stop")

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
