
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

        # ==========================================
        # ROBOT GEOMETRY
        # ==========================================

        self.ROBOT_WIDTH = 0.34
        self.ROBOT_LENGTH = 0.45
        self.MARGIN = 0.03

        self.HALF_WIDTH = (
            self.ROBOT_WIDTH / 2 + self.MARGIN
        )

        self.HALF_LENGTH = (
            self.ROBOT_LENGTH / 2 + self.MARGIN
        )

        self.PASSAGE_WIDTH = 0.45

        # ==========================================
        # SAFETY CONFIGURATION
        # ==========================================

        self.FRONT_STOP = 0.12
        self.REAR_STOP = 0.12

        self.SIDE_STOP = 0.075
        self.CORNER_STOP = 0.05

        self.FORWARD_SPEED = 0.05
        self.SIDE_SPEED = 0.05

        # Short future movement envelope.
        # This is NOT a physical movement increment.

        self.PREDICTION_DISTANCE = 0.025

        self.PASSAGE_LOOKAHEAD = 0.15

        # ==========================================
        # RADAR CONFIGURATION
        # ==========================================

        self.RADAR_SAMPLES = 17

        self.HALF_FOV = math.radians(15)

        self.SCAN_TIMEOUT = 30.0

        # Maximum displacement before refreshing
        # the temporary local obstacle information.

        self.SCAN_TRAVEL_LIMIT = 0.50

        self.scan_origin = None
        self.scan_counter = 0

        self.scan_id = None
        self.scan_complete = False
        self.scan_complete_time = 0.0

        self.scan_reason = 'INITIAL'

        self.pending = []
        self.local_points = []
        self.world_points = []

        self.sample_count = {
            'left': 0,
            'right': 0
        }

        # ==========================================
        # AVOIDANCE CONFIGURATION
        # ==========================================

        self.MAX_SEARCH_DISTANCE = 3.0

        self.EDGE_JUMP = 0.08
        self.CLEAR_READINGS = 3
        self.EDGE_BUFFER = 0.02

        self.PROBE_DISTANCE = 0.04

        self.avoidance_active = False
        self.avoidance_side = None
        self.avoidance_origin = None

        self.saved_front_distance = None

        self.edge_count = 0
        self.edge_candidate = None
        self.edge_found = False

        self.target_lateral = None

        self.search_distance = 0.0
        self.search_last_pose = None
        self.search_switches = 0

        # ==========================================
        # RECOVERY CONFIGURATION
        # ==========================================

        self.RECOVERY_TRIGGER = 0.055
        self.RECOVERY_TARGET = 0.08

        self.RECOVERY_MAX_DISTANCE = 0.06

        self.recovery_side = None

        # ==========================================
        # DATA VALIDATION
        # ==========================================

        self.SENSOR_TIMEOUT = 0.5
        self.ODOM_TIMEOUT = 0.5

        self.MAX_YAW_ERROR = math.radians(2)
        self.MAX_DRIFT = 0.03

        self.STALL_TIMEOUT = 2.0

        self.distances = {}
        self.sensor_times = {}
        self.sensor_stamps = {}
        self.sensor_max = {}

        self.pose = None
        self.odom_time = 0.0

        # ==========================================
        # STATE MACHINE
        # ==========================================

        self.state = 'WAIT_DATA'
        self.state_time = time.monotonic()

        self.motion = 'stop'
        self.motion_origin = None

        self.motion_progress = 0.0
        self.last_progress_time = 0.0

        self.last_command = None
        self.last_log_time = 0.0

        # ==========================================
        # ROS PUBLISHERS
        # ==========================================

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

        # ==========================================
        # TF
        # ==========================================

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # ==========================================
        # SENSOR SUBSCRIBERS
        # ==========================================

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

        # ==========================================
        # RADAR SUBSCRIBERS
        # ==========================================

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

        self.subs.append(
            self.create_subscription(
                String,
                '/virabot/scan_status',
                self.status_callback,
                10
            )
        )

        self.subs.append(
            self.create_subscription(
                Odometry,
                '/odom',
                self.odom_callback,
                10
            )
        )

        # Continuous control at 20 Hz.

        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.log(
            'ViraBot continuous navigation started'
        )

        self.log(
            'Radar: 160 degrees, 17 samples per side'
        )

    # ==========================================
    # BASIC HELPERS
    # ==========================================

    def log(self, message):

        self.get_logger().info(message)

    def motor(self, command):

        self.motor_pub.publish(
            String(data=command)
        )

        if command != self.last_command:

            self.log(f'Motor: {command}')

            self.last_command = command

    def change_state(self, state):

        if state != self.state:

            self.log(
                f'{self.state} -> {state}'
            )

        self.state = state
        self.state_time = time.monotonic()

    def blocked(self, reason):

        self.motor('stop')

        self.motion = 'stop'

        self.get_logger().warning(reason)

        self.change_state('BLOCKED')

    def moving(self):

        return self.state in (
            'FORWARD',
            'SEARCH_OPENING',
            'COMPENSATE',
            'PROBE',
            'RECOVERY'
        )

    # ==========================================
    # SENSOR DATA VALIDATION
    # ==========================================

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

    def odom_ready(self):

        return (
            self.pose is not None
            and time.monotonic() - self.odom_time
            < self.ODOM_TIMEOUT
        )

    # ==========================================
    # LIVE ULTRASONIC CALLBACK
    # ==========================================

    def sensor_callback(self, msg, side):

        value = float(msg.range)

        stamp = (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec
        )

        previous = self.sensor_stamps.get(side)

        if (
            stamp != (0, 0)
            and previous is not None
            and stamp <= previous
        ):
            return

        if stamp != (0, 0):

            self.sensor_stamps[side] = stamp

        # Unknown sensor readings are not
        # considered safe clearance.

        if not (
            math.isfinite(value)
            and msg.min_range <= value <= msg.max_range
        ):

            self.distances.pop(side, None)

            if side == 'front':

                self.edge_count = 0
                self.edge_candidate = None

            if self.moving():

                self.request_scan(
                    f'INVALID_SENSOR_{side}'
                )

            return

        self.distances[side] = value

        self.sensor_times[side] = time.monotonic()

        self.sensor_max[side] = msg.max_range

        if not self.moving():
            return

        # Immediate front stopping.

        if (
            self.motion == 'forward'
            and side == 'front'
            and value <= self.FRONT_STOP
        ):

            self.log(
                f'FRONT STOP: {value*100:.1f} cm'
            )

            self.request_scan('FRONT_OBSTACLE')
            return

        # Live safety in the selected direction.

        if not self.direction_clear(self.motion):

            self.request_scan(
                f'LIVE_SAFETY_{side}'
            )

            return

        # Track fresh front readings while
        # continuously moving sideways.

        if (
            side == 'front'
            and self.state == 'SEARCH_OPENING'
            and self.avoidance_active
            and not self.edge_found
        ):

            self.track_front_edge(value)

    # ==========================================
    # ODOMETRY
    # ==========================================

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        self.pose = (p.x, p.y, yaw)
        self.odom_time = time.monotonic()

        # Track total avoidance distance,
        # including changes in direction.

        if self.avoidance_active:

            if self.search_last_pose is not None:

                ox, oy = self.search_last_pose

                self.search_distance += math.hypot(
                    p.x - ox,
                    p.y - oy
                )

            self.search_last_pose = (
                p.x,
                p.y
            )

    def displacement(self, origin):

        x0, y0, yaw0 = origin
        x, y, yaw = self.pose

        dx = x - x0
        dy = y - y0

        longitudinal = (
            dx*math.cos(yaw0)
            + dy*math.sin(yaw0)
        )

        lateral = (
            -dx*math.sin(yaw0)
            + dy*math.cos(yaw0)
        )

        yaw_error = math.atan2(
            math.sin(yaw-yaw0),
            math.cos(yaw-yaw0)
        )

        return longitudinal, lateral, yaw_error

    # ==========================================
    # RADAR CALLBACKS
    # ==========================================

    def radar_callback(self, msg, side):

        if self.state != 'SCANNING':
            return

        if not math.isfinite(msg.range):
            return

        self.pending.append(
            (side, msg, time.monotonic())
        )

    def status_callback(self, msg):

        if self.state != 'SCANNING':
            return

        try:

            data = json.loads(msg.data)

        except (ValueError, TypeError):

            return

        status = data.get('state')
        scan_id = data.get('scan_id')

        if status == 'scanning':

            self.scan_id = scan_id

        elif (
            status == 'complete'
            and self.scan_id is not None
            and scan_id == self.scan_id
        ):

            self.scan_complete = True

            self.scan_complete_time = (
                time.monotonic()
            )

        elif (
            status in (
                'failed',
                'canceled',
                'cancelled'
            )
            and scan_id == self.scan_id
        ):

            self.blocked('Radar scan failed')

    # ==========================================
    # PROCESS RADAR MEASUREMENTS
    # ==========================================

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

                if (
                    time.monotonic() - received
                    < 2.0
                ):

                    remaining.append(
                        (side, msg, received)
                    )

                continue

            distance = float(msg.range)

            if not (
                msg.min_range
                <= distance
                <= msg.max_range
            ):
                continue

            self.sample_count[side] += 1

            if distance >= msg.max_range - 0.01:
                continue

            t = tf.transform.translation
            q = tf.transform.rotation

            angle = math.atan2(
                2 * (q.w*q.z + q.x*q.y),
                1 - 2 * (q.y*q.y + q.z*q.z)
            )

            half_fov = msg.field_of_view / 2

            # Represent the uncertainty of the
            # ultrasonic detection beam.

            for offset in (
                -half_fov,
                -half_fov/2,
                0.0,
                half_fov/2,
                half_fov
            ):

                a = angle + offset

                px = t.x + distance*math.cos(a)
                py = t.y + distance*math.sin(a)

                self.local_points.append(
                    (px, py)
                )

        self.pending = remaining

    # ==========================================
    # EVENT-DRIVEN SCANNING
    # ==========================================

    def request_scan(self, reason):

        if self.state in (
            'STOPPING',
            'SCANNING',
            'BLOCKED'
        ):
            return

        self.motor('stop')

        self.motion = 'stop'

        self.scan_reason = reason

        if not self.edge_found:

            self.edge_count = 0
            self.edge_candidate = None

        self.log(f'SCAN REQUEST: {reason}')

        self.change_state('STOPPING')

    def start_scan(self):

        if not self.odom_ready():

            self.blocked(
                'Odometry unavailable before scan'
            )

            return

        self.motor('stop')

        self.scan_counter += 1

        self.pending.clear()
        self.local_points.clear()

        self.sample_count = {
            'left': 0,
            'right': 0
        }

        self.scan_id = None
        self.scan_complete = False
        self.scan_complete_time = 0.0

        self.scan_origin = self.pose

        self.log(
            f'FULL RADAR SCAN #{self.scan_counter}: '
            f'{self.scan_reason}'
        )

        self.change_state('SCANNING')

        self.scan_pub.publish(
            String(data='scan')
        )

    # ==========================================
    # SAVE RADAR POINTS IN ODOM COORDINATES
    # ==========================================

    def save_scan(self):

        x, y, yaw = self.scan_origin

        c = math.cos(yaw)
        s = math.sin(yaw)

        self.world_points = [

            (
                x + px*c - py*s,
                y + px*s + py*c
            )

            for px, py in self.local_points
        ]

        self.log(
            f'SCAN SAVED: '
            f'{len(self.world_points)} obstacle points'
        )

    # ==========================================
    # CONTINUOUS OBSTACLE TRANSFORMATION
    #
    # Updated while moving, without radar sweep.
    # ==========================================

    def current_points(self):

        x, y, yaw = self.pose

        c = math.cos(yaw)
        s = math.sin(yaw)

        points = [

            (
                (wx-x)*c + (wy-y)*s,
                -(wx-x)*s + (wy-y)*c
            )

            for wx, wy in self.world_points
        ]

        # Add current fixed sensor measurements.

        geometry = {

            'front': (0.230, 0.0, 0.0),

            'rear': (-0.210, 0.0, math.pi),

            'left': (0.0, 0.155, math.pi/2),

            'right': (0.0, -0.155, -math.pi/2)
        }

        for side, (sx, sy, angle) in geometry.items():

            if side not in self.distances:
                continue

            d = self.distances[side]

            if d >= self.sensor_max[side] - 0.01:
                continue

            for offset in (
                -self.HALF_FOV,
                0.0,
                self.HALF_FOV
            ):

                a = angle + offset

                points.append((
                    sx + d*math.cos(a),
                    sy + d*math.sin(a)
                ))

        return points

    def distance_from_scan(self):

        if self.scan_origin is None:
            return float('inf')

        x, y, _ = self.pose
        sx, sy, _ = self.scan_origin

        return math.hypot(
            x-sx,
            y-sy
        )

    # ==========================================
    # DIRECTIONAL LIVE SAFETY
    # ==========================================

    def direction_clear(self, command):

        if not self.sensors_ready():
            return False

        f = self.distances['front']
        b = self.distances['rear']
        l = self.distances['left']
        r = self.distances['right']

        if command == 'forward':

            return (
                f > self.FRONT_STOP
                and l > self.CORNER_STOP
                and r > self.CORNER_STOP
            )

        if command == 'backward':

            return (
                b > self.REAR_STOP
                and l > self.CORNER_STOP
                and r > self.CORNER_STOP
            )

        if command == 'strafe_left':

            return (
                l > self.SIDE_STOP
                and f > self.CORNER_STOP
                and b > self.CORNER_STOP
            )

        if command == 'strafe_right':

            return (
                r > self.SIDE_STOP
                and f > self.CORNER_STOP
                and b > self.CORNER_STOP
            )

        return False

    # ==========================================
    # MOVEMENT VECTOR
    # ==========================================

    def movement_vector(self, command, distance):

        vectors = {

            'forward': (distance, 0.0),

            'backward': (-distance, 0.0),

            'strafe_left': (0.0, distance),

            'strafe_right': (0.0, -distance)
        }

        return vectors[command]

    # ==========================================
    # SWEPT FOOTPRINT
    # ==========================================

    def path_clear(
        self,
        dx,
        dy,
        points,
        passage=False,
        recovery=False
    ):

        hw = self.HALF_WIDTH
        hl = self.HALF_LENGTH

        if passage:

            hw = max(
                hw,
                self.PASSAGE_WIDTH/2
            )

        xmin = -hl + min(0.0, dx)
        xmax = hl + max(0.0, dx)

        ymin = -hw + min(0.0, dy)
        ymax = hw + max(0.0, dy)

        for px, py in points:

            inside = (
                xmin <= px <= xmax
                and ymin <= py <= ymax
            )

            if not inside:
                continue

            # A recovery motion may escape
            # a violated margin, but must not
            # move toward the offending point.

            if recovery:

                initially_inside = (
                    abs(px) <= hl
                    and abs(py) <= hw
                )

                inside_body = (
                    abs(px)
                    <= self.ROBOT_LENGTH/2

                    and abs(py)
                    <= self.ROBOT_WIDTH/2
                )

                moving_away = (

                    (
                        dy > 0
                        and py < -self.ROBOT_WIDTH/2
                    )

                    or (
                        dy < 0
                        and py > self.ROBOT_WIDTH/2
                    )

                    or (
                        dx > 0
                        and px < -self.ROBOT_LENGTH/2
                    )

                    or (
                        dx < 0
                        and px > self.ROBOT_LENGTH/2
                    )
                )

                if (
                    initially_inside
                    and not inside_body
                    and moving_away
                ):

                    continue

            return False

        return True

    # ==========================================
    # CONTINUOUS MOVEMENT PREDICTION
    # ==========================================

    def motion_clear(
        self,
        command,
        points,
        recovery=False
    ):

        if not self.direction_clear(command):
            return False

        dx, dy = self.movement_vector(
            command,
            self.PREDICTION_DISTANCE
        )

        return self.path_clear(
            dx,
            dy,
            points,
            recovery=recovery
        )

    # ==========================================
    # CALCULATE FURTHEST USABLE SIDE DISTANCE
    #
    # The increments here are mathematical,
    # NOT physical movement increments.
    # ==========================================

    def usable_side_distance(self, side, points):

        command = 'strafe_' + side

        if not self.direction_clear(command):
            return 0.0

        available = max(
            0.0,
            self.distances[side]
            - self.SIDE_STOP
            - self.PREDICTION_DISTANCE
        )

        available = min(
            available,
            self.SCAN_TRAVEL_LIMIT
        )

        resolution = 0.01

        count = int(
            available / resolution
        )

        best = 0.0

        for i in range(1, count + 1):

            distance = i * resolution

            dx, dy = self.movement_vector(
                command,
                distance
            )

            if not self.path_clear(
                dx,
                dy,
                points
            ):
                break

            best = distance

        return best

    # ==========================================
    # PASSAGE VERIFICATION
    # ==========================================

    def passage_clear(self, points):

        if not self.direction_clear('forward'):
            return False

        if self.distances['front'] <= (
            self.FRONT_STOP
            + self.PROBE_DISTANCE
            + self.PREDICTION_DISTANCE
        ):
            return False

        return self.path_clear(
            self.PASSAGE_LOOKAHEAD,
            0.0,
            points,
            passage=True
        )

    # ==========================================
    # RESET OBSTACLE MEMORY
    # ==========================================

    def reset_avoidance(self):

        self.avoidance_active = False

        self.avoidance_side = None
        self.avoidance_origin = None

        self.saved_front_distance = None

        self.edge_found = False
        self.edge_count = 0
        self.edge_candidate = None

        self.target_lateral = None

        self.search_distance = 0.0
        self.search_last_pose = None
        self.search_switches = 0

    # ==========================================
    # TOTAL LATERAL DISPLACEMENT
    # ==========================================

    def avoidance_travel(self):

        if not self.avoidance_active:
            return 0.0

        _, lateral, _ = self.displacement(
            self.avoidance_origin
        )

        sign = (
            1.0
            if self.avoidance_side == 'left'
            else -1.0
        )

        return sign*lateral

    # ==========================================
    # SELECT BEST AVOIDANCE DIRECTION
    # ==========================================

    def begin_avoidance(self, points):

        left = self.usable_side_distance(
            'left',
            points
        )

        right = self.usable_side_distance(
            'right',
            points
        )

        self.log(
            f'USABLE CLEARANCE: '
            f'L={left*100:.1f} cm, '
            f'R={right*100:.1f} cm'
        )

        if max(left, right) < (
            self.PREDICTION_DISTANCE
        ):

            self.blocked(
                'No safe lateral escape'
            )

            return

        if abs(left-right) < 0.01:

            side = (
                'left'
                if self.distances['left']
                > self.distances['right']
                else 'right'
            )

        else:

            side = (
                'left'
                if left > right
                else 'right'
            )

        self.reset_avoidance()

        self.avoidance_active = True
        self.avoidance_side = side
        self.avoidance_origin = self.pose

        self.saved_front_distance = (
            self.distances['front']
        )

        self.search_last_pose = (
            self.pose[0],
            self.pose[1]
        )

        self.log(
            f'AVOIDANCE START: {side}'
        )

        self.log(
            f'Saved front distance: '
            f'{self.saved_front_distance*100:.1f} cm'
        )

        self.start_motion(
            'strafe_' + side,
            'SEARCH_OPENING'
        )

    # ==========================================
    # CONTINUOUS FRONT EDGE DETECTION
    # ==========================================

    def track_front_edge(self, front):

        if not self.odom_ready():

            self.edge_count = 0
            self.edge_candidate = None

            return

        threshold = (
            self.saved_front_distance
            + self.EDGE_JUMP
        )

        if front >= threshold:

            if self.edge_count == 0:

                self.edge_candidate = (
                    self.avoidance_travel()
                )

            self.edge_count += 1

        else:

            self.edge_count = 0
            self.edge_candidate = None

        if self.edge_count < self.CLEAR_READINGS:
            return

        # Use position from the first clear reading
        # to reduce detection-confirmation overshoot.

        edge_position = max(
            0.0,
            self.edge_candidate
        )

        beam = (
            self.saved_front_distance
            * math.tan(self.HALF_FOV)
        )

        compensation = max(
            0.0,
            self.HALF_WIDTH - beam
        )

        compensation += self.EDGE_BUFFER

        self.target_lateral = (
            edge_position + compensation
        )

        self.edge_found = True

        self.log('FRONT EDGE DETECTED')

        self.log(
            f'Compensation: '
            f'{compensation*100:.1f} cm'
        )

        self.log(
            f'Lateral target: '
            f'{self.target_lateral*100:.1f} cm'
        )

        # Change state WITHOUT stopping the motor.
        # Continue the same sideways movement.

        self.change_state('COMPENSATE')

    # ==========================================
    # CONTINUE SAVED AVOIDANCE AFTER SCAN
    # ==========================================

    def resume_avoidance(self, points):

        if self.search_distance >= (
            self.MAX_SEARCH_DISTANCE
        ):

            self.blocked(
                'Maximum avoidance distance reached'
            )

            return

        # Only enter an opening after verification.

        if self.passage_clear(points):

            if (
                self.edge_found
                or self.distances['front']
                >= self.saved_front_distance
                + self.EDGE_JUMP
            ):

                self.log('OPENING VERIFIED')

                self.start_motion(
                    'forward',
                    'PROBE'
                )

                return

        side = self.avoidance_side

        command = 'strafe_' + side

        if self.motion_clear(
            command,
            points
        ):

            if self.edge_found:

                remaining = (
                    self.target_lateral
                    - self.avoidance_travel()
                )

                if remaining <= 0:

                    # Opening has not been verified.
                    # Continue searching instead of
                    # repeatedly stopping at old target.

                    self.edge_found = False

                    self.edge_count = 0
                    self.edge_candidate = None

                    self.target_lateral = None

                    self.saved_front_distance = (
                        self.distances['front']
                    )

                    self.avoidance_origin = (
                        self.pose
                    )

                    self.start_motion(
                        command,
                        'SEARCH_OPENING'
                    )

                else:

                    self.start_motion(
                        command,
                        'COMPENSATE'
                    )

            else:

                self.start_motion(
                    command,
                    'SEARCH_OPENING'
                )

            return

        # Try the opposite direction once
        # if the selected corridor is blocked.

        other = (
            'right'
            if side == 'left'
            else 'left'
        )

        other_command = 'strafe_' + other

        if (
            self.search_switches < 1
            and self.motion_clear(
                other_command,
                points
            )
        ):

            self.search_switches += 1

            self.avoidance_side = other
            self.avoidance_origin = self.pose

            self.saved_front_distance = (
                self.distances['front']
            )

            self.edge_found = False
            self.edge_count = 0
            self.edge_candidate = None

            self.target_lateral = None

            self.log(
                f'Changing search direction: {other}'
            )

            self.start_motion(
                other_command,
                'SEARCH_OPENING'
            )

            return

        self.blocked(
            'Both search options unavailable'
        )

    # ==========================================
    # CLEARANCE RECOVERY
    # ==========================================

    def try_recovery(self, points):

        opposite = {

            'left': 'strafe_right',

            'right': 'strafe_left',

            'front': 'backward',

            'rear': 'forward'
        }

        close = [

            side

            for side in opposite

            if self.distances[side]
            <= self.RECOVERY_TRIGGER
        ]

        if not close:
            return False

        for side in sorted(
            close,
            key=lambda s: self.distances[s]
        ):

            command = opposite[side]

            if not self.motion_clear(
                command,
                points,
                recovery=True
            ):
                continue

            self.reset_avoidance()

            self.recovery_side = side

            self.log(
                f'RECOVERY: {side}, '
                f'{self.distances[side]*100:.1f} cm'
            )

            self.start_motion(
                command,
                'RECOVERY'
            )

            return True

        self.blocked(
            'Clearance recovery unavailable'
        )

        return True

    # ==========================================
    # DECISION AFTER A FULL SCAN
    # ==========================================

    def decide(self):

        points = self.current_points()

        self.log(
            f'Sensors: {self.distances}'
        )

        # Highest priority: recovery.

        if self.try_recovery(points):
            return

        # Verify a completed forward probe.

        if self.scan_reason == 'PROBE_COMPLETE':

            if self.passage_clear(points):

                self.log('PROBE SUCCESS')

                self.reset_avoidance()

            else:

                self.log(
                    'Probe detected another restriction'
                )

                self.reset_avoidance()

        # Continue an active avoidance maneuver.

        if self.avoidance_active:

            self.resume_avoidance(points)
            return

        # Normal forward travel.

        if self.motion_clear(
            'forward',
            points
        ):

            self.start_motion(
                'forward',
                'FORWARD'
            )

            return

        # Forward path is blocked.

        self.begin_avoidance(points)

    # ==========================================
    # START CONTINUOUS MOVEMENT
    # ==========================================

    def start_motion(self, command, state):

        if not self.direction_clear(command):

            self.blocked(
                'Unsafe movement rejected'
            )

            return

        self.motion = command

        self.motion_origin = self.pose

        self.motion_progress = 0.0

        self.last_progress_time = (
            time.monotonic()
        )

        self.change_state(state)

        self.motor(command)

    # ==========================================
    # MOVEMENT PROGRESS AND HEADING
    # ==========================================

    def check_motion_progress(self):

        longitudinal, lateral, yaw_error = (
            self.displacement(
                self.motion_origin
            )
        )

        if self.motion == 'forward':

            progress = longitudinal
            drift = abs(lateral)

        elif self.motion == 'backward':

            progress = -longitudinal
            drift = abs(lateral)

        elif self.motion == 'strafe_left':

            progress = lateral
            drift = abs(longitudinal)

        else:

            progress = -lateral
            drift = abs(longitudinal)

        if (
            abs(yaw_error) > self.MAX_YAW_ERROR
            or drift > self.MAX_DRIFT
            or progress < -0.01
        ):

            self.blocked(
                'Unexpected heading or movement drift'
            )

            return None

        # Detect a stalled robot.

        if progress >= self.motion_progress + 0.002:

            self.motion_progress = progress

            self.last_progress_time = (
                time.monotonic()
            )

        if (
            time.monotonic()
            - self.last_progress_time
            > self.STALL_TIMEOUT
        ):

            self.blocked(
                'Robot movement stalled'
            )

            return None

        return progress

    # ==========================================
    # CONTINUOUS NAVIGATION CALCULATIONS
    # ==========================================

    def update_motion(self):

        # Check live safety before every
        # movement command.

        if not self.direction_clear(self.motion):

            self.request_scan(
                'DIRECTIONAL_SAFETY'
            )

            return

        progress = self.check_motion_progress()

        if progress is None:
            return

        # Transform saved radar measurements
        # into the CURRENT robot position.

        points = self.current_points()

        # Check the next short swept footprint.
        # No physical stopping interval is used.

        recovery = (
            self.state == 'RECOVERY'
        )

        if not self.motion_clear(
            self.motion,
            points,
            recovery=recovery
        ):

            self.request_scan(
                'PREDICTED_PATH_BLOCKED'
            )

            return

        # ======================================
        # FORWARD MOVEMENT
        # ======================================

        if self.state == 'FORWARD':

            if self.distances['front'] <= (
                self.FRONT_STOP
            ):

                self.request_scan(
                    'FRONT_OBSTACLE'
                )

                return

        # ======================================
        # CONTINUOUS SIDEWAYS SEARCH
        # ======================================

        elif self.state == 'SEARCH_OPENING':

            if self.search_distance >= (
                self.MAX_SEARCH_DISTANCE
            ):

                self.blocked(
                    'Maximum search distance reached'
                )

                return

        # ======================================
        # BLIND-ZONE COMPENSATION
        # ======================================

        elif self.state == 'COMPENSATE':

            travelled = self.avoidance_travel()

            remaining = (
                self.target_lateral - travelled
            )

            if self.search_distance >= (
                self.MAX_SEARCH_DISTANCE
            ):

                self.blocked(
                    'Maximum search distance reached'
                )

                return

            if remaining <= 0:

                self.log(
                    'Lateral compensation completed'
                )

                self.request_scan(
                    'VERIFY_OPENING'
                )

                return

        # ======================================
        # FORWARD PASSAGE PROBE
        # ======================================

        elif self.state == 'PROBE':

            if progress >= self.PROBE_DISTANCE:

                self.request_scan(
                    'PROBE_COMPLETE'
                )

                return

        # ======================================
        # RECOVERY
        # ======================================

        elif self.state == 'RECOVERY':

            clearance = self.distances[
                self.recovery_side
            ]

            if clearance >= self.RECOVERY_TARGET:

                self.log(
                    'Recovery clearance restored'
                )

                self.recovery_side = None

                self.request_scan(
                    'RECOVERY_COMPLETE'
                )

                return

            if progress >= (
                self.RECOVERY_MAX_DISTANCE
            ):

                self.request_scan(
                    'RECOVERY_REASSESS'
                )

                return

        # ======================================
        # SAVED SCAN COVERAGE
        # ======================================

        if self.distance_from_scan() >= (
            self.SCAN_TRAVEL_LIMIT
            - self.PREDICTION_DISTANCE
        ):

            self.request_scan(
                'SCAN_COVERAGE_LIMIT'
            )

            return

        # ======================================
        # CONTINUE WITHOUT STOPPING
        # ======================================

        self.motor(self.motion)

        # Diagnostic logging once per second.

        now = time.monotonic()

        if now - self.last_log_time >= 1.0:

            self.log(
                f'{self.state}: '
                f'front={self.distances["front"]*100:.1f} cm, '
                f'left={self.distances["left"]*100:.1f} cm, '
                f'right={self.distances["right"]*100:.1f} cm, '
                f'travel={progress*100:.1f} cm'
            )

            if self.state == 'COMPENSATE':

                remaining = (
                    self.target_lateral
                    - self.avoidance_travel()
                )

                self.log(
                    f'Compensation remaining: '
                    f'{max(0.0, remaining)*100:.1f} cm'
                )

            self.last_log_time = now

    # ==========================================
    # MAIN FINITE STATE MACHINE
    # ==========================================

    def control_loop(self):

        now = time.monotonic()

        elapsed = now - self.state_time

        # --------------------------------------
        # SAFE STOP
        # --------------------------------------

        if self.state == 'BLOCKED':

            self.motor('stop')
            return

        # --------------------------------------
        # WAIT FOR INITIAL DATA
        # --------------------------------------

        if self.state == 'WAIT_DATA':

            self.motor('stop')

            if (
                self.sensors_ready()
                and self.odom_ready()
            ):

                self.request_scan('INITIAL')

            return

        # --------------------------------------
        # STOP BEFORE SCANNING
        # --------------------------------------

        if self.state == 'STOPPING':

            self.motor('stop')

            if elapsed >= 0.3:

                self.start_scan()

            return

        # --------------------------------------
        # RADAR SCANNING
        # --------------------------------------

        if self.state == 'SCANNING':

            self.motor('stop')

            self.process_radar()

            if (
                self.scan_complete
                and not self.pending
                and now - self.scan_complete_time
                >= 0.5
            ):

                if min(
                    self.sample_count.values()
                ) < self.RADAR_SAMPLES:

                    self.blocked(
                        f'Incomplete radar scan: '
                        f'{self.sample_count}'
                    )

                    return

                if not self.odom_ready():

                    self.blocked(
                        'Odometry missing after scan'
                    )

                    return

                movement = self.distance_from_scan()

                if movement > 0.01:

                    self.blocked(
                        'Robot moved during scan'
                    )

                    return

                self.save_scan()

                self.change_state('SETTLING')

            elif elapsed > self.SCAN_TIMEOUT:

                self.scan_pub.publish(
                    String(data='scan_cancel')
                )

                self.blocked(
                    'Radar scan timeout'
                )

            return

        # --------------------------------------
        # WAIT FOR NORMAL SENSOR POSITIONS
        # --------------------------------------

        if self.state == 'SETTLING':

            self.motor('stop')

            if (
                elapsed >= 0.3
                and self.sensors_ready()
                and self.odom_ready()
            ):

                # Require new side readings
                # after servo return.

                fresh_sides = all(

                    self.sensor_times.get(
                        side, 0.0
                    ) >= self.state_time

                    for side in ('left', 'right')
                )

                if fresh_sides:

                    self.decide()

            if (
                self.state == 'SETTLING'
                and elapsed > 3.0
            ):

                self.blocked(
                    'Sensors unavailable after scan'
                )

            return

        # --------------------------------------
        # LIVE SENSOR AND ODOMETRY VALIDATION
        # --------------------------------------

        if (
            not self.sensors_ready()
            or not self.odom_ready()
        ):

            self.request_scan(
                'STALE_SENSOR_OR_ODOMETRY'
            )

            return

        # --------------------------------------
        # CONTINUOUS MOVEMENT STATES
        # --------------------------------------

        if self.moving():

            self.update_motion()


# ==============================================
# MAIN
# ==============================================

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
