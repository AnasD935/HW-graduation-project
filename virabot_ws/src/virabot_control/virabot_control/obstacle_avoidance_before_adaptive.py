
import math
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from std_msgs.msg import String
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


class ObstacleAvoidance(Node):

    def __init__(self):

        super().__init__('obstacle_avoidance')

        # =====================================
        # ROBOT GEOMETRY
        # =====================================

        self.ROBOT_WIDTH = 0.34
        self.ROBOT_LENGTH = 0.45
        self.MARGIN = 0.03

        self.HALF_WIDTH = (
            self.ROBOT_WIDTH / 2 + self.MARGIN
        )

        self.HALF_LENGTH = (
            self.ROBOT_LENGTH / 2 + self.MARGIN
        )

        # =====================================
        # SAFETY CONFIGURATION
        # =====================================

        self.FRONT_LIMIT = 0.35
        self.SIDE_LIMIT = 0.18
        self.CORNER_LIMIT = 0.05

        self.STRAFE_STEP = 0.10
        self.FORWARD_STEP = 0.15

        self.SENSOR_TIMEOUT = 1.0
        self.SCAN_TIMEOUT = 30.0
        self.MOVE_TIMEOUT = 6.0

        self.MAX_YAW_ERROR = math.radians(2)
        self.MAX_DRIFT = 0.02

        # =====================================
        # STATE VARIABLES
        # =====================================

        self.state = 'STOP'
        self.state_time = time.monotonic()

        self.distances = {}
        self.sensor_times = {}

        self.pose = None
        self.odom_time = 0.0

        self.start_pose = None
        self.motion = None
        self.preferred_side = None

        self.scan_id = None
        self.scan_complete = False
        self.complete_time = 0.0

        self.pending = []
        self.points = []

        self.sample_count = {
            'left': 0,
            'right': 0
        }

        self.last_command = None
        self.last_warning = 0.0

        # =====================================
        # ROS 2 PUBLISHERS
        # =====================================

        self.motor_pub = self.create_publisher(
            String,
            '/virabot/motor_cmd',
            10
        )

        self.scan_pub = self.create_publisher(
            String,
            '/virabot/scan_cmd',
            10
        )

        # =====================================
        # TF LISTENER
        # =====================================

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # =====================================
        # SENSOR SUBSCRIBERS
        # =====================================

        self.subs = []

        for side in ('front', 'rear', 'left', 'right'):

            self.subs.append(
                self.create_subscription(
                    Range,
                    f'/virabot/sensors/{side}',
                    lambda msg, s=side:
                        self.sensor_callback(msg, s),
                    10
                )
            )

        # =====================================
        # RADAR SUBSCRIBERS
        # =====================================

        for side in ('left', 'right'):

            self.subs.append(
                self.create_subscription(
                    Range,
                    f'/virabot/radar/{side}/range',
                    lambda msg, s=side:
                        self.radar_callback(msg, s),
                    10
                )
            )

        # =====================================
        # SCAN STATUS SUBSCRIBER
        # =====================================

        self.subs.append(
            self.create_subscription(
                String,
                '/virabot/scan_status',
                self.status_callback,
                10
            )
        )

        # =====================================
        # ODOMETRY SUBSCRIBER
        # =====================================

        self.subs.append(
            self.create_subscription(
                Odometry,
                '/odom',
                self.odom_callback,
                10
            )
        )

        # =====================================
        # CONTROL LOOP
        # =====================================

        self.timer = self.create_timer(
            0.10,
            self.control_loop
        )

        self.get_logger().info(
            'ViraBot geometric sideways avoidance started'
        )

        self.get_logger().info(
            f'Robot footprint: '
            f'{self.ROBOT_WIDTH:.2f} x '
            f'{self.ROBOT_LENGTH:.2f} m'
        )

        self.get_logger().info(
            f'Safety footprint: '
            f'{2 * self.HALF_WIDTH:.2f} x '
            f'{2 * self.HALF_LENGTH:.2f} m'
        )

    # =====================================
    # SENSOR CALLBACK
    # =====================================

    def sensor_callback(self, msg, side):

        value = float(msg.range)

        if (
            math.isfinite(value)
            and msg.min_range <= value <= msg.max_range
        ):

            self.distances[side] = value

            self.sensor_times[side] = (
                time.monotonic()
            )

        else:

            self.distances.pop(side, None)

    # =====================================
    # ODOMETRY CALLBACK
    # =====================================

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z)
        )

        self.pose = (
            p.x,
            p.y,
            yaw
        )

        self.odom_time = time.monotonic()

    # =====================================
    # RADAR CALLBACK
    # =====================================

    def radar_callback(self, msg, side):

        if self.state != 'SCANNING':
            return

        if not math.isfinite(msg.range):
            return

        self.pending.append(
            (
                side,
                msg,
                time.monotonic()
            )
        )

    # =====================================
    # SCAN STATUS CALLBACK
    # =====================================

    def status_callback(self, msg):

        if self.state != 'SCANNING':
            return

        try:

            data = json.loads(msg.data)

        except (ValueError, TypeError):

            return

        state = data.get('state')
        scan_id = data.get('scan_id')

        if state == 'scanning':

            self.scan_id = scan_id

        elif (
            state == 'complete'
            and self.scan_id is not None
            and scan_id == self.scan_id
        ):

            self.scan_complete = True

            self.complete_time = (
                time.monotonic()
            )

        elif (
            state in ('failed', 'canceled')
            and scan_id == self.scan_id
        ):

            self.motor('stop')

            self.change_state('BLOCKED')

    # =====================================
    # TRANSFORM RADAR MEASUREMENTS
    # =====================================

    def process_radar(self):

        remaining = []

        for side, msg, received in self.pending:

            try:

                tf = self.tf_buffer.lookup_transform(
                    'base_link',
                    msg.header.frame_id,
                    Time.from_msg(msg.header.stamp)
                )

            except Exception:

                if time.monotonic() - received < 2.0:

                    remaining.append(
                        (side, msg, received)
                    )

                continue

            self.sample_count[side] += 1

            distance = float(msg.range)

            # Maximum range means no detected obstacle.

            if distance >= msg.max_range - 0.01:

                continue

            if distance < msg.min_range:

                continue

            t = tf.transform.translation

            q = tf.transform.rotation

            angle = math.atan2(
                2 * (q.w * q.z + q.x * q.y),
                1 - 2 * (q.y * q.y + q.z * q.z)
            )

            half_fov = msg.field_of_view / 2

            # Approximate ultrasonic beam uncertainty.

            for offset in (
                -half_fov,
                -half_fov / 2,
                0.0,
                half_fov / 2,
                half_fov
            ):

                a = angle + offset

                px = (
                    t.x
                    + distance * math.cos(a)
                )

                py = (
                    t.y
                    + distance * math.sin(a)
                )

                self.points.append(
                    (px, py)
                )

        self.pending = remaining

    # =====================================
    # MOTOR COMMAND
    # =====================================

    def motor(self, command):

        self.motor_pub.publish(
            String(data=command)
        )

        if command != self.last_command:

            self.get_logger().info(
                f'Motor: {command}'
            )

            self.last_command = command

    # =====================================
    # STATE TRANSITION
    # =====================================

    def change_state(self, state):

        if self.state != state:

            self.get_logger().info(
                f'{self.state} -> {state}'
            )

        self.state = state

        self.state_time = time.monotonic()

    # =====================================
    # SENSOR AVAILABILITY
    # =====================================

    def sensors_ready(self):

        now = time.monotonic()

        return all(

            side in self.distances

            and now - self.sensor_times[side]
            < self.SENSOR_TIMEOUT

            for side in (
                'front',
                'rear',
                'left',
                'right'
            )
        )

    # =====================================
    # ODOMETRY AVAILABILITY
    # =====================================

    def odom_ready(self):

        return (

            self.pose is not None

            and time.monotonic() - self.odom_time
            < self.SENSOR_TIMEOUT
        )

    # =====================================
    # START RADAR SCANNING
    # =====================================

    def start_scan(self):

        self.motor('stop')

        self.points.clear()
        self.pending.clear()

        self.sample_count = {
            'left': 0,
            'right': 0
        }

        self.scan_id = None
        self.scan_complete = False
        self.complete_time = 0.0

        self.change_state('SCANNING')

        self.scan_pub.publish(
            String(data='scan')
        )

    # =====================================
    # SWEPT FOOTPRINT COLLISION CHECK
    #
    # ROS +X = Forward
    # ROS +Y = Left
    # =====================================

    def path_clear(self, dx, dy):

        x_min = (
            -self.HALF_LENGTH
            + min(0.0, dx)
        )

        x_max = (
            self.HALF_LENGTH
            + max(0.0, dx)
        )

        y_min = (
            -self.HALF_WIDTH
            + min(0.0, dy)
        )

        y_max = (
            self.HALF_WIDTH
            + max(0.0, dy)
        )

        for px, py in self.points:

            if (
                x_min <= px <= x_max
                and y_min <= py <= y_max
            ):

                return False

        return True

    # =====================================
    # DIRECTIONAL SAFETY CHECK
    # =====================================

    def direction_clear(self, command):

        if not self.sensors_ready():

            return False

        f = self.distances['front']
        b = self.distances['rear']
        l = self.distances['left']
        r = self.distances['right']

        if command == 'forward':

            return (
                f > self.FRONT_LIMIT
                and l > self.CORNER_LIMIT
                and r > self.CORNER_LIMIT
            )

        if command == 'strafe_left':

            return (
                l > self.SIDE_LIMIT
                and f > self.CORNER_LIMIT
                and b > self.CORNER_LIMIT
            )

        if command == 'strafe_right':

            return (
                r > self.SIDE_LIMIT
                and f > self.CORNER_LIMIT
                and b > self.CORNER_LIMIT
            )

        return False

    # =====================================
    # START CONTROLLED MOVEMENT
    # =====================================

    def start_motion(self, command):

        self.motion = command

        self.start_pose = self.pose

        self.change_state('MOVING')

    # =====================================
    # DECISION ALGORITHM
    # =====================================

    def decide(self):

        # -----------------------------
        # Debugging information
        # -----------------------------

        sensor_values = {
            side: round(value, 3)
            for side, value in self.distances.items()
        }

        radar_values = [
            (
                round(px, 3),
                round(py, 3)
            )
            for px, py in self.points
        ]

        self.get_logger().info(
            f'Sensors: {sensor_values}'
        )

        self.get_logger().info(
            f'Radar points: {radar_values}'
        )

        # -----------------------------
        # Geometric checks
        # -----------------------------

        geo_forward = self.path_clear(
            self.FORWARD_STEP,
            0.0
        )

        geo_left = self.path_clear(
            0.0,
            self.STRAFE_STEP
        )

        geo_right = self.path_clear(
            0.0,
            -self.STRAFE_STEP
        )

        self.get_logger().info(
            f'Geometric checks: '
            f'F={geo_forward}, '
            f'L={geo_left}, '
            f'R={geo_right}'
        )

        # -----------------------------
        # Directional sensor checks
        # -----------------------------

        sensor_forward = self.direction_clear(
            'forward'
        )

        sensor_left = self.direction_clear(
            'strafe_left'
        )

        sensor_right = self.direction_clear(
            'strafe_right'
        )

        self.get_logger().info(
            f'Directional checks: '
            f'F={sensor_forward}, '
            f'L={sensor_left}, '
            f'R={sensor_right}'
        )

        # -----------------------------
        # Combined safety checks
        # -----------------------------

        forward_clear = (
            sensor_forward
            and geo_forward
        )

        left_clear = (
            sensor_left
            and geo_left
        )

        right_clear = (
            sensor_right
            and geo_right
        )

        self.get_logger().info(
            f'Final decision: '
            f'Forward={forward_clear}, '
            f'Left={left_clear}, '
            f'Right={right_clear}'
        )

        # -----------------------------
        # Prefer forward movement
        # -----------------------------

        if forward_clear:

            self.preferred_side = None

            self.start_motion('forward')

            return

        # -----------------------------
        # Continue existing avoidance
        # direction
        # -----------------------------

        if (
            self.preferred_side == 'left'
            and left_clear
        ):

            self.start_motion('strafe_left')

            return

        if (
            self.preferred_side == 'right'
            and right_clear
        ):

            self.start_motion('strafe_right')

            return

        # -----------------------------
        # Select the clearer side
        # -----------------------------

        if left_clear and right_clear:

            self.preferred_side = (

                'left'

                if self.distances['left']
                >= self.distances['right']

                else 'right'
            )

        elif left_clear:

            self.preferred_side = 'left'

        elif right_clear:

            self.preferred_side = 'right'

        else:

            self.motor('stop')

            self.get_logger().warning(
                'No safe movement detected'
            )

            self.change_state('BLOCKED')

            return

        self.start_motion(
            'strafe_' + self.preferred_side
        )

    # =====================================
    # CLOSED LOOP MOVEMENT
    # =====================================

    def update_motion(self):

        x0, y0, yaw0 = self.start_pose

        x, y, yaw = self.pose

        dx = x - x0
        dy = y - y0

        # World displacement converted
        # into the original robot frame.

        longitudinal = (

            dx * math.cos(yaw0)

            + dy * math.sin(yaw0)
        )

        lateral = (

            -dx * math.sin(yaw0)

            + dy * math.cos(yaw0)
        )

        yaw_error = math.atan2(

            math.sin(yaw - yaw0),

            math.cos(yaw - yaw0)
        )

        if self.motion == 'forward':

            progress = longitudinal

            drift = abs(lateral)

            target = self.FORWARD_STEP

        else:

            progress = (

                lateral

                if self.motion == 'strafe_left'

                else -lateral
            )

            drift = abs(longitudinal)

            target = self.STRAFE_STEP

        # -----------------------------
        # Unexpected movement
        # -----------------------------

        if (

            abs(yaw_error) > self.MAX_YAW_ERROR

            or drift > self.MAX_DRIFT

            or progress < -0.02
        ):

            self.motor('stop')

            self.get_logger().warning(
                f'Unexpected movement: '
                f'drift={drift:.3f} m, '
                f'yaw_error='
                f'{math.degrees(yaw_error):.2f} deg'
            )

            self.change_state('BLOCKED')

            return

        # -----------------------------
        # Movement completed
        # -----------------------------

        if progress >= target:

            self.motor('stop')

            self.get_logger().info(
                f'Movement completed: '
                f'{progress:.3f} m'
            )

            self.change_state('STOP')

            return

        # -----------------------------
        # Live safety check
        # -----------------------------

        if not self.direction_clear(self.motion):

            self.motor('stop')

            self.get_logger().warning(
                'Movement interrupted by sensor safety'
            )

            self.change_state('STOP')

            return

        # -----------------------------
        # Movement timeout
        # -----------------------------

        if (

            time.monotonic() - self.state_time

            > self.MOVE_TIMEOUT
        ):

            self.motor('stop')

            self.get_logger().warning(
                f'Movement timeout: '
                f'{self.motion}, '
                f'progress={progress:.3f} m'
            )

            self.change_state('BLOCKED')

            return

        # Publish continuously for watchdog.

        self.motor(self.motion)

    # =====================================
    # MAIN CONTROL LOOP
    # =====================================

    def control_loop(self):

        now = time.monotonic()

        elapsed = now - self.state_time

        # -----------------------------
        # SCANNING
        # -----------------------------

        if self.state == 'SCANNING':

            self.motor('stop')

            self.process_radar()

            if (

                self.scan_complete

                and not self.pending

                and now - self.complete_time > 0.5
            ):

                if min(self.sample_count.values()) < 19:

                    self.get_logger().warning(
                        f'Incomplete scan: '
                        f'{self.sample_count}'
                    )

                    self.change_state('BLOCKED')

                    return

                self.get_logger().info(
                    f'Radar samples: '
                    f'{self.sample_count}'
                )

                self.get_logger().info(
                    f'Radar obstacle points: '
                    f'{len(self.points)}'
                )

                self.change_state('SETTLING')

            elif elapsed > self.SCAN_TIMEOUT:

                self.scan_pub.publish(
                    String(data='scan_cancel')
                )

                self.motor('stop')

                self.get_logger().warning(
                    'Radar scan timeout'
                )

                self.change_state('BLOCKED')

            return

        # -----------------------------
        # DATA SAFETY
        # -----------------------------

        if (
            not self.sensors_ready()
            or not self.odom_ready()
        ):

            self.motor('stop')

            if now - self.last_warning > 2.0:

                self.get_logger().warning(
                    'Waiting for sensor/odometry data'
                )

                self.last_warning = now

            if self.state != 'STOP':

                self.change_state('STOP')

            return

        # -----------------------------
        # STOP
        # -----------------------------

        if self.state == 'STOP':

            self.motor('stop')

            if elapsed >= 0.5:

                self.start_scan()

        # -----------------------------
        # SETTLING
        # -----------------------------

        elif self.state == 'SETTLING':

            self.motor('stop')

            if elapsed >= 0.5:

                self.decide()

        # -----------------------------
        # MOVING
        # -----------------------------

        elif self.state == 'MOVING':

            self.update_motion()

        # -----------------------------
        # BLOCKED
        # -----------------------------

        elif self.state == 'BLOCKED':

            self.motor('stop')

            if elapsed >= 3.0:

                self.start_scan()


# =====================================
# MAIN
# =====================================

def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            node.motor('stop')

            node.scan_pub.publish(
                String(data='scan_cancel')
            )

            time.sleep(0.2)

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
