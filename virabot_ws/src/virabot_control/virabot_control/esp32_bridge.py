
import urllib.request
import urllib.error

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


ESP32_URL = "http://192.168.4.1"

# Wheel commands
WHEEL_COMMANDS = {
    "forward",
    "backward",
    "left",
    "right",
    "strafe_left",
    "strafe_right",
    "stop",
}

# Arm commands
ARM_COMMANDS = {
    "arm_up": "up",
    "arm_down": "down",
    "arm_stop": "stop",
}


class ESP32Bridge(Node):

    def __init__(self):
        super().__init__("esp32_bridge")

        self.subscription = self.create_subscription(
            String,
            "/virabot/cmd",
            self.command_callback,
            10,
        )

        self.get_logger().info("ViraBot ESP32 bridge started")
        self.get_logger().info("Listening on /virabot/cmd")

    def send_command(self, endpoint, command):

        url = f"{ESP32_URL}/{endpoint}?cmd={command}"

        try:
            with urllib.request.urlopen(url, timeout=3) as response:

                result = response.read().decode("utf-8")

                self.get_logger().info(
                    f"{endpoint} command {command}: {result}"
                )

        except (urllib.error.URLError, TimeoutError) as error:

            self.get_logger().error(
                f"ESP32 connection failed: {error}"
            )

    def command_callback(self, msg):

        command = msg.data.strip().lower()

        # Wheel movement
        if command in WHEEL_COMMANDS:

            self.send_command("move", command)

        # Stepper motor movement
        elif command in ARM_COMMANDS:

            arm_command = ARM_COMMANDS[command]

            self.send_command("arm", arm_command)

        else:

            self.get_logger().warning(
                f"Invalid command: {command}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = ESP32Bridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
