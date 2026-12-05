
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
        # MOVEMENT CONFIGURATION
        # =====================================

        self.FRONT_TARGET = 0.10
        self.FRONT_LIMIT = 0.09

        self.SIDE_LIMIT = 0.07
        self.CORNER_LIMIT = 0.05

        self.MAX_FORWARD_STEP = 0.15
        self.MAX_STRAFE_STEP = 0.03

        self.MIN_STEP = 0.01

        self.FORWARD_BUFFER = 0.03
        self.SIDE_BUFFER = 0.02

        self.FORWARD_LOOKAHEAD = 0.15
        self.MAX_SIDE_SEARCH = 1.0

        self.SENSOR_TIMEOUT = 1.0
        self.SCAN_TIMEOUT = 30.0
        self.MOVE_TIMEOUT = 6.0


        # CLEARANCE RECOVERY
        self.RECOVERY_TRIGGER = 0.055
        self.RECOVERY_TARGET = 0.08
        self.RECOVERY_STEP = 0.02
        self.RECOVERY_BUFFER = 0.02
        self.RECOVERY_TIMEOUT = 4.0

        self.recovery_side = None
        self.recovery_motion = None
        self.recovery_start = None
        self.recovery_distance = 0.0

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
        self.target_distance = 0.0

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

        for side in (
            'front',
            'rear',
            'left',
            'right'
        ):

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
        # CONTROL LOOP - 20 Hz
        # =====================================

        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info(
            'ViraBot minimum-distance avoidance with recovery started'
        )

        self.get_logger().info(
            f'Safety footprint: '
            f'{2*self.HALF_WIDTH:.2f} x '
            f'{2*self.HALF_LENGTH:.2f} m'
        )

        self.get_logger().info(
            f'Maximum strafe step: '
            f'{self.MAX_STRAFE_STEP*100:.1f} cm'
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
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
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
                2 * (q.w*q.z + q.x*q.y),
                1 - 2 * (q.y*q.y + q.z*q.z)
            )

            half_fov = msg.field_of_view / 2

            # Preserve ultrasonic beam uncertainty.

            for offset in (
                -half_fov,
                -half_fov / 2,
                0.0,
                half_fov / 2,
                half_fov
            ):

                a = angle + offset

                px = t.x + distance * math.cos(a)
                py = t.y + distance * math.sin(a)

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
    # SENSOR VALIDATION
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
    # ODOMETRY VALIDATION
    # =====================================

    def odom_ready(self):

        return (

            self.pose is not None

            and time.monotonic() - self.odom_time
            < self.SENSOR_TIMEOUT
        )

    # =====================================
    # START RADAR SCAN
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

        extra_x = (
            self.FORWARD_BUFFER
            if dx != 0 else 0.0
        )

        extra_y = (
            self.SIDE_BUFFER
            if dy != 0 else 0.0
        )

        x_min = (
            -self.HALF_LENGTH
            + min(0.0, dx)
            - extra_x
        )

        x_max = (
            self.HALF_LENGTH
            + max(0.0, dx)
            + extra_x
        )

        y_min = (
            -self.HALF_WIDTH
            + min(0.0, dy)
            - extra_y
        )

        y_max = (
            self.HALF_WIDTH
            + max(0.0, dy)
            + extra_y
        )

        for px, py in self.points:

            if (
                x_min <= px <= x_max
                and y_min <= py <= y_max
            ):

                return False

        return True

    # =====================================
    # FUTURE FORWARD CORRIDOR
    # =====================================

    def future_forward_clear(self, lateral_shift):

        x_min = -self.HALF_LENGTH

        x_max = (
            self.HALF_LENGTH
            + self.FORWARD_LOOKAHEAD
        )

        y_min = (
            lateral_shift
            - self.HALF_WIDTH
        )

        y_max = (
            lateral_shift
            + self.HALF_WIDTH
        )

        for px, py in self.points:

            if (
                x_min <= px <= x_max
                and y_min <= py <= y_max
            ):

                return False

        return True

    # =====================================
    # LIVE DIRECTIONAL SAFETY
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
    # CALCULATE ADAPTIVE FORWARD STEP
    # =====================================

    def calculate_forward_step(self):

        if not self.direction_clear('forward'):
            return 0.0

        available = (
            self.distances['front']
            - self.FRONT_TARGET
            - self.FORWARD_BUFFER
        )

        maximum = min(
            self.MAX_FORWARD_STEP,
            max(0.0, available)
        )

        count = int(
            maximum / self.MIN_STEP + 1e-9
        )

        # Try largest safe step first.

        for i in range(count, 0, -1):

            step = i * self.MIN_STEP

            if self.path_clear(step, 0.0):

                return step

        return 0.0

    # =====================================
    # MINIMUM SIDEWAYS DISPLACEMENT
    # =====================================

    def required_sideways_shift(self, side):

        sign = 1.0 if side == 'left' else -1.0

        count = int(
            self.MAX_SIDE_SEARCH
            / self.MIN_STEP
        )

        for i in range(1, count + 1):

            shift = i * self.MIN_STEP

            if self.future_forward_clear(
                sign * shift
            ):

                return shift

        return None

    # =====================================
    # CALCULATE SIDEWAYS STEP
    # =====================================

    def calculate_sideways_step(self, side):

        command = 'strafe_' + side

        if not self.direction_clear(command):

            return 0.0, None

        sign = 1.0 if side == 'left' else -1.0

        required = (
            self.required_sideways_shift(side)
        )

        maximum = self.MAX_STRAFE_STEP

        if required is not None:

            maximum = min(
                maximum,
                required
            )

        # Available clearance toward the side
        # the robot intends to move.

        available = (
            self.distances[side]
            - self.SIDE_LIMIT
            - self.SIDE_BUFFER
        )

        maximum = min(

            maximum,

            max(0.0, available)
        )

        count = int(
            maximum / self.MIN_STEP + 1e-9
        )

        for i in range(count, 0, -1):

            step = i * self.MIN_STEP

            if self.path_clear(
                0.0,
                sign * step
            ):

                return step, required

        return 0.0, required

    # =====================================
    # START CONTROLLED MOVEMENT
    # =====================================

    def start_motion(self, command, distance):

        self.motion = command

        self.target_distance = distance

        self.start_pose = self.pose

        self.get_logger().info(
            f'Planned movement: {command}, '
            f'{distance*100:.1f} cm'
        )

        self.change_state('MOVING')

    # =====================================
    # DECISION ALGORITHM
    # =====================================


    # =====================================
    # RECOVERY DIRECTION SAFETY
    # =====================================

    def recovery_direction_clear(self, command):

        if not self.sensors_ready():
            return False

        f = self.distances['front']
        b = self.distances['rear']
        l = self.distances['left']
        r = self.distances['right']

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

        if command == 'backward':
            return (
                b > self.FRONT_LIMIT
                and l > self.CORNER_LIMIT
                and r > self.CORNER_LIMIT
            )

        if command == 'forward':
            return (
                f > self.FRONT_LIMIT
                and l > self.CORNER_LIMIT
                and r > self.CORNER_LIMIT
            )

        return False

    # =====================================
    # SELECT RECOVERY MOVEMENT
    # =====================================

    def start_recovery(self):

        if not self.sensors_ready() or not self.odom_ready():
            return False

        d = self.distances

        opposite = {
            'right': ('strafe_left', 'left'),
            'left': ('strafe_right', 'right'),
            'front': ('backward', 'rear'),
            'rear': ('forward', 'front')
        }

        # Continue recovering until target clearance.
        if (
            self.recovery_side is not None
            and d[self.recovery_side] >= self.RECOVERY_TARGET
        ):
            self.recovery_side = None

        close_sides = [
            side for side in d
            if d[side] <= self.RECOVERY_TRIGGER
            or side == self.recovery_side
        ]

        if not close_sides:
            return False

        close_sides.sort(key=lambda s: d[s])

        for side in close_sides:

            command, escape_side = opposite[side]

            if not self.recovery_direction_clear(command):
                continue

            limit = (
                self.SIDE_LIMIT
                if command.startswith('strafe')
                else self.FRONT_LIMIT
            )

            available = (
                d[escape_side]
                - limit
                - self.RECOVERY_BUFFER
            )

            needed = self.RECOVERY_TARGET - d[side]

            step = min(
                self.RECOVERY_STEP,
                needed,
                available
            )

            if step < 0.005:
                continue

            self.recovery_side = side
            self.recovery_motion = command
            self.recovery_start = self.pose
            self.recovery_distance = step

            self.get_logger().warning(
                f'RECOVERY: {side} obstacle '
                f'at {d[side]*100:.1f} cm'
            )

            self.get_logger().info(
                f'Escape: {command}, '
                f'{step*100:.1f} cm'
            )

            self.change_state('RECOVERY')

            return True

        self.motor('stop')

        self.get_logger().warning(
            'Recovery blocked: no clear escape direction'
        )

        self.change_state('BLOCKED')

        return True

    # =====================================
    # EXECUTE RECOVERY
    # =====================================

    def update_recovery(self):

        command = self.recovery_motion

        if not self.recovery_direction_clear(command):

            self.motor('stop')
            self.change_state('BLOCKED')
            return

        x0, y0, yaw0 = self.recovery_start
        x, y, yaw = self.pose

        dx = x - x0
        dy = y - y0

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

        if command == 'strafe_left':
            progress = lateral
            drift = abs(longitudinal)

        elif command == 'strafe_right':
            progress = -lateral
            drift = abs(longitudinal)

        elif command == 'backward':
            progress = -longitudinal
            drift = abs(lateral)

        else:
            progress = longitudinal
            drift = abs(lateral)

        if (
            abs(yaw_error) > self.MAX_YAW_ERROR
            or drift > self.MAX_DRIFT
            or progress < -0.01
        ):

            self.motor('stop')

            self.get_logger().warning(
                'Recovery movement error'
            )

            self.change_state('BLOCKED')
            return

        clearance = self.distances[self.recovery_side]

        # Stop as soon as clearance is restored.
        if clearance >= self.RECOVERY_TARGET:

            self.motor('stop')

            self.get_logger().info(
                f'Clearance restored: '
                f'{clearance*100:.1f} cm'
            )

            self.recovery_side = None
            self.preferred_side = None

            self.change_state('STOP')
            return

        # Complete one small recovery increment.
        if progress >= self.recovery_distance:

            self.motor('stop')

            self.get_logger().info(
                f'Recovery increment completed: '
                f'{progress*100:.1f} cm'
            )

            self.change_state('STOP')
            return

        if (
            time.monotonic() - self.state_time
            > self.RECOVERY_TIMEOUT
        ):

            self.motor('stop')

            self.get_logger().warning(
                'Recovery timeout'
            )

            self.change_state('BLOCKED')
            return

        self.motor(command)


    def decide(self):

        values = {

            side: round(value, 3)

            for side, value
            in self.distances.items()
        }

        self.get_logger().info(
            f'Sensors: {values}'
        )

        self.get_logger().info(
            f'Radar points: {len(self.points)}'
        )

        forward_step = (
            self.calculate_forward_step()
        )

        # =================================
        # PRIORITY 1: FORWARD
        #
        # Immediately resume forward movement
        # when a safe forward step exists.
        # =================================

        if forward_step >= self.MIN_STEP:

            self.preferred_side = None

            self.start_motion(
                'forward',
                forward_step
            )

            return

        # =================================
        # PRIORITY 2: MINIMUM STRAFE
        # =================================

        left_step, left_required = (
            self.calculate_sideways_step('left')
        )

        right_step, right_required = (
            self.calculate_sideways_step('right')
        )

        self.get_logger().info(
            f'Available steps: '
            f'F={forward_step*100:.1f} cm, '
            f'L={left_step*100:.1f} cm, '
            f'R={right_step*100:.1f} cm'
        )

        self.get_logger().info(
            f'Estimated required strafe: '
            f'L={left_required}, '
            f'R={right_required}'
        )

        options = {}

        if left_step >= self.MIN_STEP:

            options['left'] = (
                left_step,
                left_required
            )

        if right_step >= self.MIN_STEP:

            options['right'] = (
                right_step,
                right_required
            )

        # No safe movement available.

        if not options:

            self.motor('stop')

            self.get_logger().warning(
                'No safe movement detected'
            )

            self.change_state('BLOCKED')

            return

        # Preserve avoidance direction
        # to reduce left-right oscillation.

        if self.preferred_side in options:

            side = self.preferred_side

        else:

            def score(s):

                step, required = options[s]

                return (

                    required
                    if required is not None
                    else float('inf'),

                    -self.distances[s]
                )

            side = min(
                options,
                key=score
            )

        self.preferred_side = side

        step, required = options[side]

        self.start_motion(
            'strafe_' + side,
            step
        )

    # =====================================
    # CLOSED LOOP MOVEMENT
    # =====================================

    def update_motion(self):

        x0, y0, yaw0 = self.start_pose

        x, y, yaw = self.pose

        dx = x - x0
        dy = y - y0

        # Convert displacement to the
        # original robot coordinate frame.

        longitudinal = (
            dx * math.cos(yaw0)
            + dy * math.sin(yaw0)
        )

        lateral = (
            -dx * math.sin(yaw0)
            + dy * math.cos(yaw0)
        )

        yaw_error = math.atan2(
            math.sin(yaw-yaw0),
            math.cos(yaw-yaw0)
        )

        if self.motion == 'forward':

            progress = longitudinal
            drift = abs(lateral)

        elif self.motion == 'strafe_left':

            progress = lateral
            drift = abs(longitudinal)

        else:

            progress = -lateral
            drift = abs(longitudinal)

        # =================================
        # HEADING AND DRIFT SAFETY
        # =================================

        if (
            abs(yaw_error) > self.MAX_YAW_ERROR

            or drift > self.MAX_DRIFT

            or progress < -0.02
        ):

            self.motor('stop')

            self.get_logger().warning(
                f'Movement drift: {drift:.3f} m, '
                f'yaw={math.degrees(yaw_error):.2f}'
            )

            self.change_state('BLOCKED')

            return

        # =================================
        # TARGET DISTANCE REACHED
        # =================================

        if progress >= self.target_distance:

            self.motor('stop')

            self.get_logger().info(
                f'Movement completed: '
                f'{progress*100:.1f} cm'
            )

            # Stop and rescan after every
            # forward or sideways increment.

            self.change_state('STOP')

            return

        # =================================
        # LIVE SENSOR SAFETY
        # =================================

        if not self.direction_clear(self.motion):

            self.motor('stop')

            self.get_logger().warning(
                'Movement stopped by live sensor'
            )

            self.change_state('STOP')

            return

        # =================================
        # FRONT TARGET CLEARANCE
        # =================================

        if (
            self.motion == 'forward'

            and self.distances['front']
            <= self.FRONT_TARGET
        ):

            self.motor('stop')

            self.change_state('STOP')

            return

        # =================================
        # MOVEMENT TIMEOUT
        # =================================

        if (
            time.monotonic() - self.state_time
            > self.MOVE_TIMEOUT
        ):

            self.motor('stop')

            self.get_logger().warning(
                'Movement timeout'
            )

            self.change_state('BLOCKED')

            return

        # Continuous command publication
        # for the Webots watchdog.

        self.motor(self.motion)

    # =====================================
    # MAIN FINITE STATE MACHINE
    # =====================================

    def control_loop(self):

        now = time.monotonic()

        elapsed = now - self.state_time

        # =================================
        # SCANNING STATE
        # =================================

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

        # =================================
        # SENSOR AND ODOMETRY VALIDATION
        # =================================

        if (
            not self.sensors_ready()
            or not self.odom_ready()
        ):

            self.motor('stop')

            if now - self.last_warning > 2.0:

                self.get_logger().warning(
                    'Waiting for fresh sensor data'
                )

                self.last_warning = now

            if self.state != 'STOP':

                self.change_state('STOP')

            return

        # =================================
        # STOP STATE
        # =================================

        if self.state == 'STOP':

            self.motor('stop')

            if elapsed >= 0.3:

                if not self.start_recovery():
                    self.start_scan()

        # =================================
        # SETTLING STATE
        # =================================

        elif self.state == 'SETTLING':

            self.motor('stop')

            if elapsed >= 0.3:

                if not self.start_recovery():
                    self.decide()

        # =================================
        # MOVING STATE
        # =================================

        elif self.state == 'RECOVERY':

            self.update_recovery()

        elif self.state == 'MOVING':

            self.update_motion()

        # =================================
        # BLOCKED STATE
        # =================================

        elif self.state == 'BLOCKED':

            self.motor('stop')

            if elapsed >= 3.0:

                if not self.start_recovery():
                    self.start_scan()


# =========================================
# MAIN
# =========================================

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
