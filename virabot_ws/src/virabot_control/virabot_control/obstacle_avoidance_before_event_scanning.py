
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
        # MOVEMENT AND SAFETY
        # ==========================================

        self.FRONT_STOP = 0.12
        self.FRONT_TARGET = 0.12

        self.REAR_LIMIT = 0.12
        self.SIDE_LIMIT = 0.07
        self.CORNER_LIMIT = 0.05

        self.FORWARD_STEP = 0.15
        self.STRAFE_STEP = 0.03
        self.PROBE_STEP = 0.04

        self.MIN_STEP = 0.01

        self.FORWARD_BUFFER = 0.01
        self.SIDE_BUFFER = 0.015

        self.LOOKAHEAD = 0.15

        # ==========================================
        # EDGE TRACKING
        # ==========================================

        self.HALF_FOV = math.radians(15)

        self.EDGE_JUMP = 0.08
        self.CLEAR_READINGS = 3
        self.EDGE_BUFFER = 0.02

        self.MAX_AVOIDANCE_TRAVEL = 3.0
        self.SEARCH_STEP = 0.10
        self.SEARCH_SWITCH_LIMIT = 1

        self.search_switches = 0
        self.search_distance = 0.0
        self.search_last_pose = None

        self.avoidance_active = False
        self.avoidance_side = None
        self.avoidance_origin = None

        self.saved_front_distance = None

        self.edge_count = 0
        self.edge_found = False
        self.edge_position = None

        self.target_lateral = None
        self.probe_required = False

        # ==========================================
        # CLEARANCE RECOVERY
        # ==========================================

        self.RECOVERY_TRIGGER = 0.055
        self.RECOVERY_TARGET = 0.08
        self.RECOVERY_STEP = 0.02

        self.recovery_side = None

        # ==========================================
        # TIMEOUTS
        # ==========================================

        self.SENSOR_TIMEOUT = 0.5
        self.SCAN_TIMEOUT = 30.0
        self.MOVE_TIMEOUT = 6.0

        self.MAX_YAW_ERROR = math.radians(2)
        self.MAX_DRIFT = 0.02

        # ==========================================
        # STATE VARIABLES
        # ==========================================

        self.state = 'STOP'
        self.state_time = time.monotonic()

        self.distances = {}
        self.sensor_times = {}
        self.sensor_stamps = {}
        self.sensor_max = {}

        self.pose = None
        self.odom_time = 0.0

        self.motion = None
        self.motion_mode = None

        self.start_pose = None
        self.target_distance = 0.0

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
        # TF LISTENER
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

        # ==========================================
        # CONTROL LOOP - 20 Hz
        # ==========================================

        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.log(
            'ViraBot continuous opening-search controller started'
        )

        self.log(
            f'Front stopping distance: '
            f'{self.FRONT_STOP * 100:.1f} cm'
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

        if self.state != state:

            self.log(
                f'{self.state} -> {state}'
            )

        self.state = state
        self.state_time = time.monotonic()

    def blocked(self, reason):

        self.motor('stop')

        self.get_logger().warning(reason)

        self.change_state('BLOCKED')

    def interrupt_motion(self, reason):

        self.motor('stop')

        self.log(reason)

        if self.motion_mode == 'PROBE':

            self.reset_avoidance()

        self.change_state('STOP')

    # ==========================================
    # LIVE SENSOR CALLBACK
    #
    # IMPORTANT:
    # Forward stopping occurs directly here.
    # ==========================================

    def sensor_callback(self, msg, side):

        value = float(msg.range)

        stamp = (
            msg.header.stamp.sec,
            msg.header.stamp.nanosec
        )

        previous = self.sensor_stamps.get(side)

        # Reject duplicate or older measurements
        # when timestamps are available.

        if (
            stamp != (0, 0)
            and previous is not None
            and stamp <= previous
        ):

            return

        if stamp != (0, 0):

            self.sensor_stamps[side] = stamp

        # Invalid measurements must not be
        # treated as a clear path.

        if not (
            math.isfinite(value)
            and msg.min_range <= value <= msg.max_range
        ):

            self.distances.pop(side, None)

            if side == 'front':

                self.edge_count = 0

            if self.state in ('MOVING', 'SEARCH_OPENING'):

                self.interrupt_motion(
                    f'INVALID SENSOR: {side}'
                )

            return

        self.distances[side] = value

        self.sensor_times[side] = (
            time.monotonic()
        )

        self.sensor_max[side] = msg.max_range

        # ======================================
        # IMMEDIATE FRONT STOP
        # ======================================

        if (
            side == 'front'
            and self.state in ('MOVING', 'SEARCH_OPENING')
            and self.motion == 'forward'
        ):

            if value <= self.FRONT_STOP:

                self.interrupt_motion(
                    f'FRONT STOP: '
                    f'{value * 100:.1f} cm'
                )

                return

        # ======================================
        # IMMEDIATE DIRECTIONAL SAFETY
        # ======================================

        if self.state in ('MOVING', 'SEARCH_OPENING'):

            if not self.direction_clear(
                self.motion
            ):

                self.interrupt_motion(
                    f'LIVE SAFETY STOP: {side}'
                )

                return

        # ======================================
        # FRONT EDGE DETECTION WHILE STRAFING
        # ======================================

        if (
            side == 'front'
            and self.avoidance_active
            and not self.edge_found
            and self.state in ('MOVING', 'SEARCH_OPENING')
            and self.motion_mode == 'AVOID'
        ):

            self.track_front_edge(value)

    # ==========================================
    # ODOMETRY CALLBACK
    # ==========================================

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        self.pose = (p.x, p.y, yaw)

        if (
            self.avoidance_active
            and self.search_last_pose is not None
        ):

            old_x, old_y = self.search_last_pose

            self.search_distance += math.hypot(
                p.x - old_x,
                p.y - old_y
            )

        if self.avoidance_active:
            self.search_last_pose = (p.x, p.y)

        self.odom_time = time.monotonic()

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
            < self.SENSOR_TIMEOUT
        )

    def displacement(self, origin):

        x0, y0, yaw0 = origin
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
            state in ('failed', 'canceled', 'cancelled')
            and scan_id == self.scan_id
        ):

            self.blocked('Radar scan failed')

    # ==========================================
    # RADAR GEOMETRY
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

                if time.monotonic() - received < 2.0:

                    remaining.append(
                        (side, msg, received)
                    )

                continue

            self.sample_count[side] += 1

            distance = float(msg.range)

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

                self.points.append((px, py))

        self.pending = remaining

    # ==========================================
    # START SCAN
    # ==========================================

    def start_scan(self):

        self.motor('stop')

        if not self.edge_found:
            self.edge_count = 0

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

    # ==========================================
    # FIXED ULTRASONIC SENSOR GEOMETRY
    # ==========================================

    def add_fixed_sensor_points(self):

        geometry = {

            'front': (
                0.230, 0.0, 0.0
            ),

            'rear': (
                -0.210, 0.0, math.pi
            ),

            'left': (
                0.0, 0.155, math.pi / 2
            ),

            'right': (
                0.0, -0.155, -math.pi / 2
            )
        }

        for side, (x, y, angle) in geometry.items():

            d = self.distances[side]

            if d >= self.sensor_max[side] - 0.01:

                continue

            for offset in (
                -self.HALF_FOV,
                0.0,
                self.HALF_FOV
            ):

                a = angle + offset

                self.points.append((
                    x + d * math.cos(a),
                    y + d * math.sin(a)
                ))

    # ==========================================
    # SWEPT FOOTPRINT CHECK
    # ==========================================

    def path_clear(
        self,
        dx,
        dy,
        passage=False,
        recovery=False
    ):

        hw = self.HALF_WIDTH
        hl = self.HALF_LENGTH

        if passage:

            hw = max(
                hw,
                self.PASSAGE_WIDTH / 2
            )

        xmin = -hl + min(0.0, dx)
        xmax = hl + max(0.0, dx)

        ymin = -hw + min(0.0, dy)
        ymax = hw + max(0.0, dy)

        if dx > 0:

            xmax += self.FORWARD_BUFFER

        elif dx < 0:

            xmin -= self.FORWARD_BUFFER

        if dy > 0:

            ymax += self.SIDE_BUFFER

        elif dy < 0:

            ymin -= self.SIDE_BUFFER

        for px, py in self.points:

            if not (
                xmin <= px <= xmax
                and ymin <= py <= ymax
            ):

                continue

            if recovery:

                inside_margin = (
                    abs(px) <= hl
                    and abs(py) <= hw
                )

                inside_body = (
                    abs(px) <= self.ROBOT_LENGTH / 2
                    and abs(py) <= self.ROBOT_WIDTH / 2
                )

                moving_away = (

                    (
                        dy > 0
                        and py < -self.ROBOT_WIDTH / 2
                    )

                    or (
                        dy < 0
                        and py > self.ROBOT_WIDTH / 2
                    )

                    or (
                        dx > 0
                        and px < -self.ROBOT_LENGTH / 2
                    )

                    or (
                        dx < 0
                        and px > self.ROBOT_LENGTH / 2
                    )
                )

                if (
                    inside_margin
                    and not inside_body
                    and moving_away
                ):

                    continue

            return False

        return True

    # ==========================================
    # LIVE MOVEMENT SAFETY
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
                and l > self.CORNER_LIMIT
                and r > self.CORNER_LIMIT
            )

        if command == 'backward':

            return (
                b > self.REAR_LIMIT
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

    def movement_vector(self, command, step):

        vectors = {

            'forward': (step, 0.0),

            'backward': (-step, 0.0),

            'strafe_left': (0.0, step),

            'strafe_right': (0.0, -step)
        }

        return vectors[command]

    # ==========================================
    # CALCULATE SAFE MOVEMENT INCREMENT
    # ==========================================

    def safe_step(
        self,
        command,
        maximum,
        recovery=False,
        passage=False
    ):

        if not self.direction_clear(command):

            return 0.0

        destination = {

            'forward': 'front',

            'backward': 'rear',

            'strafe_left': 'left',

            'strafe_right': 'right'

        }[command]

        sideways = command.startswith('strafe')

        if sideways:

            limit = self.SIDE_LIMIT
            buffer = self.SIDE_BUFFER

        else:

            limit = (
                self.FRONT_TARGET
                if command == 'forward'
                else self.REAR_LIMIT
            )

            buffer = self.FORWARD_BUFFER

        available = (
            self.distances[destination]
            - limit
            - buffer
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

            dx, dy = self.movement_vector(
                command,
                step
            )

            if self.path_clear(
                dx,
                dy,
                passage=passage,
                recovery=recovery
            ):

                return step

        return 0.0

    # ==========================================
    # OBSTACLE MEMORY
    # ==========================================

    def reset_avoidance(self):

        self.search_switches = 0
        self.search_distance = 0.0
        self.search_last_pose = None

        self.avoidance_active = False
        self.avoidance_side = None
        self.avoidance_origin = None

        self.saved_front_distance = None

        self.edge_count = 0
        self.edge_found = False
        self.edge_position = None

        self.target_lateral = None

        self.probe_required = False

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

        return sign * lateral

    # ==========================================
    # ESTIMATE SIDEWAYS DISTANCE
    # ==========================================

    def estimate_side_shift(self, side):

        sign = (
            1.0
            if side == 'left'
            else -1.0
        )

        hw = self.PASSAGE_WIDTH / 2

        count = int(
            self.MAX_AVOIDANCE_TRAVEL
            / self.MIN_STEP
        )

        for i in range(1, count + 1):

            shift = sign * i * self.MIN_STEP

            corridor_blocked = any(

                -self.HALF_LENGTH
                <= px
                <= self.HALF_LENGTH + self.LOOKAHEAD

                and shift - hw
                <= py
                <= shift + hw

                for px, py in self.points
            )

            if corridor_blocked:

                continue

            if self.path_clear(0.0, shift):

                return abs(shift)

        return float('inf')

    # ==========================================
    # START AVOIDANCE
    # ==========================================

    def begin_avoidance(self):

        options = {}

        for side in ('left', 'right'):

            command = 'strafe_' + side

            step = self.safe_step(
                command,
                self.STRAFE_STEP
            )

            if step >= self.MIN_STEP:

                options[side] = (
                    self.estimate_side_shift(side),
                    step
                )

        if not options:

            self.blocked(
                'No safe avoidance direction'
            )

            return

        side = min(

            options,

            key=lambda s: (
                options[s][0],
                -self.distances[s]
            )
        )

        self.reset_avoidance()

        self.avoidance_active = True

        self.avoidance_side = side

        self.avoidance_origin = self.pose

        self.search_last_pose = (
            self.pose[0],
            self.pose[1]
        )

        self.saved_front_distance = (
            self.distances['front']
        )

        self.log(
            f'AVOIDANCE START: {side}'
        )

        self.log(
            f'Saved front distance: '
            f'{self.saved_front_distance*100:.1f} cm'
        )

        self.continue_avoidance()

    # ==========================================
    # LIVE FRONT EDGE DETECTION
    # ==========================================

    def track_front_edge(self, front):

        if not self.odom_ready():

            self.edge_count = 0

            return

        threshold = (
            self.saved_front_distance
            + self.EDGE_JUMP
        )

        if front >= threshold:

            self.edge_count += 1

        else:

            self.edge_count = 0

        if self.edge_count < self.CLEAR_READINGS:

            return

        self.edge_position = max(
            0.0,
            self.avoidance_travel()
        )

        beam = (
            self.saved_front_distance
            * math.tan(self.HALF_FOV)
        )

        extra = max(
            0.0,
            self.HALF_WIDTH - beam
        )

        extra += self.EDGE_BUFFER

        self.target_lateral = (
            self.edge_position + extra
        )

        self.edge_found = True

        self.log('FRONT EDGE DETECTED')

        self.log(
            f'Beam half-width: '
            f'{beam*100:.1f} cm'
        )

        self.log(
            f'Blind compensation: '
            f'{extra*100:.1f} cm'
        )

        self.log(
            f'Total lateral target: '
            f'{self.target_lateral*100:.1f} cm'
        )

        self.motor('stop')

        self.change_state('STOP')

    # ==========================================
    # PASSAGE VERIFICATION
    # ==========================================

    def passage_clear(self):

        if not self.sensors_ready():

            return False

        if not self.direction_clear('forward'):

            return False

        required = (
            self.FRONT_STOP
            + self.PROBE_STEP
            + self.FORWARD_BUFFER
        )

        if self.distances['front'] <= required:

            return False

        return self.path_clear(
            self.PROBE_STEP,
            0.0,
            passage=True
        )

    # ==========================================
    # CONTINUE AVOIDANCE
    # ==========================================


    def continue_avoidance(self):

        travelled = self.avoidance_travel()

        # Bound total search distance, including
        # any change of search direction.

        budget = (
            self.MAX_AVOIDANCE_TRAVEL
            - self.search_distance
        )

        if budget < self.MIN_STEP:

            self.blocked(
                'Maximum opening search distance reached'
            )

            return

        self.log(
            f'SEARCH: {self.avoidance_side}, '
            f'total={self.search_distance*100:.1f} cm, '
            f'front={self.distances["front"]*100:.1f} cm'
        )

        # ==================================
        # CHECK FOR AN AVAILABLE OPENING
        # ==================================

        front_changed = (
            self.distances['front']
            >= self.saved_front_distance
            + self.EDGE_JUMP
        )

        if (
            (self.edge_found or front_changed)
            and self.passage_clear()
            and self.path_clear(
                self.LOOKAHEAD,
                0.0,
                passage=True
            )
        ):

            self.log(
                'OPENING FOUND: corridor verified'
            )

            self.begin_probe()
            return

        command = (
            'strafe_' + self.avoidance_side
        )

        # ==================================
        # WALL STILL IN FRONT
        # ==================================

        if not self.edge_found:

            maximum = self.SEARCH_STEP

            self.log(
                'Wall still present: searching sideways'
            )

        # ==================================
        # EDGE FOUND: FINISH COMPENSATION
        # ==================================

        else:

            remaining = (
                self.target_lateral - travelled
            )

            self.log(
                f'Compensation remaining: '
                f'{max(0.0, remaining)*100:.1f} cm'
            )

            if remaining <= self.MIN_STEP:

                if self.passage_clear():

                    self.begin_probe()
                    return

                # Opening is still too narrow
                # or not sufficiently verified.

                self.target_lateral = (
                    travelled + self.STRAFE_STEP
                )

                maximum = self.STRAFE_STEP

                self.log(
                    'Opening restricted: continuing search'
                )

            else:

                maximum = min(
                    self.STRAFE_STEP,
                    remaining
                )

        maximum = min(maximum, budget)

        # Radar must verify the complete
        # upcoming sideways increment.

        step = self.safe_step(
            command,
            maximum
        )

        # ==================================
        # CURRENT SEARCH DIRECTION BLOCKED
        # ==================================

        if step < self.MIN_STEP:

            self.motor('stop')

            other_side = (
                'right'
                if self.avoidance_side == 'left'
                else 'left'
            )

            other_command = (
                'strafe_' + other_side
            )

            alternate_step = self.safe_step(
                other_command,
                min(self.SEARCH_STEP, budget)
            )

            if (
                alternate_step >= self.MIN_STEP
                and self.search_switches
                < self.SEARCH_SWITCH_LIMIT
            ):

                self.search_switches += 1

                self.avoidance_side = other_side
                self.avoidance_origin = self.pose

                self.saved_front_distance = (
                    self.distances['front']
                )

                self.edge_count = 0
                self.edge_found = False
                self.edge_position = None
                self.target_lateral = None

                self.log(
                    f'SEARCH DIRECTION CHANGED: '
                    f'{other_side}'
                )

                self.start_motion(
                    other_command,
                    alternate_step,
                    'AVOID'
                )

                return

            self.blocked(
                'No verified opening search direction'
            )

            return

        # ==================================
        # CONTINUE SEARCHING
        # ==================================

        self.start_motion(
            command,
            step,
            'AVOID'
        )


    def begin_probe(self):

        if not self.passage_clear():

            self.blocked(
                'Forward probe rejected'
            )

            return

        self.probe_required = True

        self.log(
            'PASSAGE VERIFIED: forward probe'
        )

        self.start_motion(
            'forward',
            self.PROBE_STEP,
            'PROBE'
        )

    def verify_probe(self):

        if not self.probe_required:

            return

        if self.passage_clear():

            self.log(
                'PROBE SUCCESS: forward path clear'
            )

            self.reset_avoidance()

        else:

            self.log(
                'PROBE FAILED: replanning'
            )

            self.reset_avoidance()

    # ==========================================
    # CLEARANCE RECOVERY
    # ==========================================

    def try_recovery(self):

        d = self.distances

        if (
            self.recovery_side is not None

            and d[self.recovery_side]
            >= self.RECOVERY_TARGET
        ):

            self.recovery_side = None

        close = [

            side

            for side in (
                'left',
                'right',
                'front',
                'rear'
            )

            if (
                d[side] <= self.RECOVERY_TRIGGER

                or side == self.recovery_side
            )
        ]

        if not close:

            return False

        opposite = {

            'left': 'strafe_right',

            'right': 'strafe_left',

            'front': 'backward',

            'rear': 'forward'
        }

        for side in sorted(
            close,
            key=lambda s: d[s]
        ):

            command = opposite[side]

            needed = (
                self.RECOVERY_TARGET - d[side]
            )

            maximum = min(
                self.RECOVERY_STEP,
                needed
            )

            step = self.safe_step(
                command,
                maximum,
                recovery=True
            )

            if step < self.MIN_STEP:

                continue

            self.recovery_side = side

            self.reset_avoidance()

            self.log(
                f'RECOVERY: {side} obstacle '
                f'at {d[side]*100:.1f} cm'
            )

            self.start_motion(
                command,
                step,
                'RECOVERY'
            )

            return True

        self.blocked(
            'Recovery unavailable'
        )

        return True

    # ==========================================
    # MAIN DECISION
    # ==========================================

    def decide(self):

        readings = {

            side: round(value, 3)

            for side, value
            in self.distances.items()
        }

        self.log(
            f'Sensors: {readings}'
        )

        self.add_fixed_sensor_points()

        # Priority 1: Restore clearance.

        if self.try_recovery():

            return

        # Priority 2: Verify probe.

        self.verify_probe()

        # Priority 3: Continue saved avoidance.

        if self.avoidance_active:

            self.continue_avoidance()

            return

        # Priority 4: Forward approach.

        if self.distances['front'] > self.FRONT_STOP:

            step = self.safe_step(
                'forward',
                self.FORWARD_STEP
            )

            if step >= self.MIN_STEP:

                self.start_motion(
                    'forward',
                    step,
                    'NORMAL'
                )

                return

        # Priority 5: Avoid obstacle.

        self.begin_avoidance()

    # ==========================================
    # START MOVEMENT
    # ==========================================

    def start_motion(
        self,
        command,
        distance,
        mode
    ):

        # Never start forward movement if
        # the live front reading is unsafe.

        if not self.direction_clear(command):

            self.blocked(
                'Movement rejected by live sensors'
            )

            return

        self.motion = command
        self.motion_mode = mode

        self.start_pose = self.pose

        self.target_distance = distance

        self.log(
            f'{mode}: {command}, '
            f'{distance*100:.1f} cm'
        )

        if mode == 'AVOID':
            self.change_state('SEARCH_OPENING')
        else:
            self.change_state('MOVING')

    # ==========================================
    # CLOSED LOOP MOVEMENT
    # ==========================================

    def update_motion(self):

        if (
            self.avoidance_active
            and self.search_distance
            >= self.MAX_AVOIDANCE_TRAVEL
        ):

            self.blocked(
                'Opening search distance limit reached'
            )

            return

        # ======================================
        # CHECK FRONT DISTANCE FIRST
        # ======================================

        if self.motion == 'forward':

            front = self.distances.get('front')

            if (
                front is None
                or front <= self.FRONT_STOP
            ):

                self.interrupt_motion(
                    'FRONT SAFETY STOP'
                )

                return

        # ======================================
        # LIVE SAFETY FOR EVERY DIRECTION
        # ======================================

        if not self.direction_clear(self.motion):

            self.interrupt_motion(
                'Live directional safety stop'
            )

            return

        # ======================================
        # ODOMETRY FEEDBACK
        # ======================================

        longitudinal, lateral, yaw_error = (
            self.displacement(self.start_pose)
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

        # ======================================
        # HEADING SAFETY
        # ======================================

        if (
            abs(yaw_error) > self.MAX_YAW_ERROR

            or drift > self.MAX_DRIFT

            or progress < -0.01
        ):

            self.blocked(
                'Unexpected movement or drift'
            )

            return

        # ======================================
        # RECOVERY TARGET
        # ======================================

        if (
            self.motion_mode == 'RECOVERY'

            and self.recovery_side is not None

            and self.distances[self.recovery_side]
            >= self.RECOVERY_TARGET
        ):

            self.motor('stop')

            self.recovery_side = None

            self.log(
                'Recovery clearance restored'
            )

            self.change_state('STOP')

            return

        # ======================================
        # SIDEWAYS COMPENSATION TARGET
        # ======================================

        if (
            self.motion_mode == 'AVOID'

            and self.edge_found

            and self.target_lateral is not None

            and self.avoidance_travel()
            >= self.target_lateral
        ):

            self.motor('stop')

            self.log(
                'Blind compensation target reached'
            )

            self.change_state('STOP')

            return

        # ======================================
        # MOVEMENT DISTANCE COMPLETED
        # ======================================

        if progress >= self.target_distance:

            self.motor('stop')

            self.log(
                f'Movement completed: '
                f'{progress*100:.1f} cm'
            )

            if self.motion == 'forward':

                self.log(
                    f'Current front distance: '
                    f'{self.distances["front"]*100:.1f} cm'
                )

            self.change_state('STOP')

            return

        # ======================================
        # MOVEMENT TIMEOUT
        # ======================================

        if (
            time.monotonic() - self.state_time
            > self.MOVE_TIMEOUT
        ):

            self.blocked('Movement timeout')

            return

        # ======================================
        # SEND MOVEMENT COMMAND
        # ======================================

        self.motor(self.motion)

    # ==========================================
    # MAIN FINITE STATE MACHINE
    # ==========================================

    def control_loop(self):

        now = time.monotonic()

        elapsed = now - self.state_time

        # ======================================
        # SCANNING
        # ======================================

        if self.state == 'SCANNING':

            self.motor('stop')

            self.process_radar()

            if (
                self.scan_complete

                and not self.pending

                and now - self.complete_time > 0.5
            ):

                if min(
                    self.sample_count.values()
                ) < 19:

                    self.blocked(
                        f'Incomplete scan: '
                        f'{self.sample_count}'
                    )

                    return

                self.log(
                    f'Radar points: '
                    f'{len(self.points)}'
                )

                self.change_state('SETTLING')

            elif elapsed > self.SCAN_TIMEOUT:

                self.scan_pub.publish(
                    String(data='scan_cancel')
                )

                self.blocked('Radar timeout')

            return

        # ======================================
        # BLOCKED
        # ======================================

        if self.state == 'BLOCKED':

            self.motor('stop')

            return

        # ======================================
        # SENSOR AND ODOMETRY VALIDATION
        # ======================================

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

            if self.state in ('MOVING', 'SEARCH_OPENING'):

                self.reset_avoidance()

                self.change_state('STOP')

            elif self.state == 'SETTLING':

                if elapsed > 3.0:

                    self.blocked(
                        'Sensor data unavailable after scan'
                    )

            return

        # ======================================
        # STOP
        # ======================================

        if self.state == 'STOP':

            self.motor('stop')

            if elapsed >= 0.3:

                self.start_scan()

        # ======================================
        # SETTLING
        # ======================================

        elif self.state == 'SETTLING':

            self.motor('stop')

            if elapsed >= 0.3:

                self.decide()

        # ======================================
        # MOVING
        # ======================================

        elif self.state in ('MOVING', 'SEARCH_OPENING'):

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
