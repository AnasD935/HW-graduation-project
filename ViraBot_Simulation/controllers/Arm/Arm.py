from controller import Supervisor, Keyboard
import math
import json
import socket
import time

# Webots kinematic prototype: local +Y forward, +X right, Z up.
MOVE_SPEED = 0.08
STRAFE_SPEED = 0.05
ROTATION_SPEED = 0.60
FRONT_CLEARANCE = 0.10
SIDE_CLEARANCE = 0.050  # 3.5 cm body clearance at centered side sensor
CORNER_CLEARANCE = 0.05
FORWARD_SIDE_CLEARANCE = 0.047
COMMAND_TIMEOUT = 0.75
SCAN_ANGLES = list(range(-80, 81, 10))
SERVO_TOLERANCE = math.radians(2)
SERVO_SETTLE = 0.12
SERVO_TIMEOUT = 6.0  # wall seconds per target

robot = Supervisor()
step = int(robot.getBasicTimeStep())
node = robot.getSelf()
translation = node.getField('translation')
rotation = node.getField('rotation')
wheels = [robot.getDevice(n) for n in ('front_left_motor', 'front_right_motor', 'rear_left_motor', 'rear_right_motor')]
for motor in wheels:
    motor.setPosition(float('inf'))
    motor.setVelocity(0)
arm = robot.getDevice('arm_linear_motor')
arm_position = 0.0
arm.setVelocity(0.05)
arm.setPosition(arm_position)
servo = {s: robot.getDevice(s+'_servo') for s in ('left','right')}
position = {s: robot.getDevice(s+'_servo_position') for s in servo}
sensors = {s: robot.getDevice(s+'_distance_sensor') for s in ('front','rear','left','right')}
sensor_nodes = {s: robot.getFromDevice(d._tag) for s,d in sensors.items()}
if any(n is None for n in sensor_nodes.values()):
    raise RuntimeError('Cannot resolve sensor scene nodes')
for d in list(position.values()) + list(sensors.values()):
    d.enable(step)
for m in servo.values():
    m.setVelocity(1.5)
    m.setPosition(0)
keyboard = Keyboard()
keyboard.enable(step)
MOVES = {'forward':(0,1,0),'backward':(0,-1,0),'left':(0,0,1),'right':(0,0,-1),
         'strafe_left':(-1,0,0),'strafe_right':(1,0,0),'forward_left':(-1,1,0),
         'forward_right':(1,1,0),'backward_left':(-1,-1,0),'backward_right':(1,-1,0),'stop':(0,0,0)}
command = 'stop'
arm_direction = 0
last_command = time.monotonic()
scan_state = 'homing'
scan_id = 0
scan_index = 0
scan_data = {'left':[], 'right':[]}
target = 0.0
started = time.monotonic()
stable_since = None
last_warning = 0.0
last_telemetry = 0.0
client = None
rx = b''
tx = b''
server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(('0.0.0.0',8765))
server.listen(1)
server.setblocking(False)
kinematic_pose = None
kinematic_yaw = None


def send(message):
    global tx
    if client is not None:
        tx += (json.dumps(message, allow_nan=False)+'\n').encode()


def status(state, reason=None):
    msg = {'type':'scan_status','state':state,'scan_id':scan_id}
    if reason is not None:
        msg['reason'] = reason
    send(msg)
    print('Scan:', state, scan_id, reason or '', flush=True)


def distance(side):
    value = float(sensors[side].getValue())
    if not math.isfinite(value) or value < 0:
        return None
    # Preserve near readings as dangerous instead of dropping them at bridge.
    return min(2.0, max(0.02, value))


def pose_snapshot():
    p = node.getPosition()
    r = node.getOrientation()
    yaw = math.atan2(r[4], r[1])
    poses = {}
    for side, sensor_node in sensor_nodes.items():
        m = sensor_node.getPose(node)
        poses[side] = {'xyz':[m[7],-m[3],m[11]],
                       'matrix':[m[4],m[5],m[6],-m[0],-m[1],-m[2],m[8],m[9],m[10]]}
    return {'sim_time':robot.getTime(),'robot_pose':[p[0],p[1],yaw],'sensor_poses':poses}


def stop():
    global command
    command = 'stop'
    for m in wheels:
        m.setVelocity(0)


def aim(degrees):
    global target, started, stable_since
    target = math.radians(degrees)
    servo['left'].setPosition(target)
    servo['right'].setPosition(-target)
    started = time.monotonic()
    stable_since = None


def start_scan():
    global scan_state, scan_index, scan_data, scan_id, arm_direction
    if scan_state != 'idle':
        if scan_state == 'scanning' or scan_state == 'returning':
            status('scanning')  # Duplicate request, not a second sweep.
        else:
            status('busy', scan_state)
        return
    stop()
    arm_direction = 0
    scan_id += 1
    scan_index = 0
    scan_data = {'left':[], 'right':[]}
    scan_state = 'scanning'
    aim(SCAN_ANGLES[0])
    status('scanning')


def cancel_scan():
    global scan_state
    stop()
    if scan_state != 'idle':
        scan_state = 'canceling'
        aim(0)
        status('canceling')


def update_scan():
    global scan_state, scan_index, stable_since
    if scan_state == 'idle' or scan_state == 'fault':
        return
    now = time.monotonic()
    errors = [abs(position['left'].getValue()-target), abs(position['right'].getValue()+target)]
    if all(math.isfinite(e) and e <= SERVO_TOLERANCE for e in errors):
        if stable_since is None:
            stable_since = now
    else:
        stable_since = None
    if now-started > SERVO_TIMEOUT:
        reason = f'target={math.degrees(target):.1f}, errors_deg={[round(math.degrees(e),1) for e in errors]}'
        stop()
        if scan_state in ('homing','canceling'):
            scan_state = 'fault'
            status('failed', 'homing: '+reason)
        else:
            status('failed', reason)
            scan_state = 'homing'
            aim(0)
        return
    if stable_since is None or now-stable_since < SERVO_SETTLE:
        return
    if scan_state in ('homing','canceling'):
        old = scan_state
        scan_state = 'idle'
        status('canceled' if old == 'canceling' else 'idle')
        return
    if scan_state == 'returning':
        scan_state = 'idle'
        send({'type':'radar','scan_id':scan_id,**scan_data})
        status('complete')
        return
    snapshot = pose_snapshot()
    readings = {s:distance(s) for s in servo}
    send({'type':'radar_sample','scan_id':scan_id,**snapshot,**readings})
    for side in servo:
        pose = snapshot['sensor_poses'][side]
        m = pose['matrix']
        scan_data[side].append({'angle_deg':math.degrees(position[side].getValue()),
                                'range_m':readings[side], 'xyz':pose['xyz'],
                                'bearing':math.atan2(m[3],m[0]),
                                'robot_pose':snapshot['robot_pose']})
    scan_index += 1
    if scan_index == len(SCAN_ANGLES):
        scan_state = 'returning'
        aim(0)
    else:
        aim(SCAN_ANGLES[scan_index])


def handle(line):
    global command, arm_direction, last_command
    line = line.strip().lower()
    if line == 'scan':
        start_scan()
    elif line == 'scan_cancel':
        cancel_scan()
    elif line == 'stop':
        stop()
        last_command = time.monotonic()
    elif line == 'arm_stop':
        arm_direction = 0
    elif scan_state == 'idle':
        if line in MOVES:
            command = line
            last_command = time.monotonic()
        elif line in ('arm_up','arm_down'):
            arm_direction = 1 if line == 'arm_up' else -1
            last_command = time.monotonic()


def disconnect():
    global client, rx, tx, arm_direction
    if client is not None:
        client.close()
    client = None
    rx = tx = b''
    stop()
    arm_direction = 0
    cancel_scan()


def network():
    global client, rx, tx
    if client is None:
        try:
            client, _ = server.accept()
            client.setblocking(False)
            stop()
            status(scan_state)
            print('ROS 2 bridge connected', flush=True)
        except BlockingIOError:
            return
    try:
        try:
            data = client.recv(4096)
            if not data:
                disconnect()
                return
            rx += data
            while b'\n' in rx:
                line, rx = rx.split(b'\n',1)
                handle(line.decode('utf-8',errors='ignore'))
        except BlockingIOError:
            pass
        if len(rx)>16384 or len(tx)>65536:
            disconnect()
            return
        if tx:
            try:
                n = client.send(tx)
                tx = tx[n:]
            except BlockingIOError:
                pass
    except OSError:
        disconnect()


def check_movement_safety(x,y,w):
    global last_warning
    required = {}
    if y:
        required['front' if y>0 else 'rear'] = FRONT_CLEARANCE
        required.update(left=FORWARD_SIDE_CLEARANCE,right=FORWARD_SIDE_CLEARANCE)
    if x:
        required['right' if x>0 else 'left'] = SIDE_CLEARANCE
        for s in ('front','rear'):
            required[s] = max(required.get(s,0),CORNER_CLEARANCE)
    if w:
        for s in sensors:
            required[s] = max(required.get(s,0),0.35)
    for s, limit in required.items():
        d = distance(s)
        if d is None or d <= limit:
            now = time.monotonic()
            if now-last_warning > 0.5:
                print(f'SAFETY STOP: {s}, distance={d}, limit={limit:.3f}', flush=True)
                last_warning = now
            return False
    return True


def move(dt):
    global arm_position, arm_direction, kinematic_pose, kinematic_yaw
    if kinematic_pose is None:
        kinematic_pose = list(translation.getSFVec3f())
        r = node.getOrientation()
        kinematic_yaw = math.atan2(r[3],r[0])
    if scan_state != 'idle':
        stop()
    x,y,w = MOVES[command]
    if not check_movement_safety(x,y,w):
        stop()
        x=y=w=0
    norm = max(1.0,math.hypot(x,y))
    x,y=x/norm,y/norm
    yaw=kinematic_yaw
    vx,vy=STRAFE_SPEED*x,MOVE_SPEED*y
    kinematic_pose[0] += dt*(vx*math.cos(yaw)-vy*math.sin(yaw))
    kinematic_pose[1] += dt*(vx*math.sin(yaw)+vy*math.cos(yaw))
    kinematic_yaw += ROTATION_SPEED*w*dt
    # No wheel propulsion mixed with kinematic displacement.
    if x or y or w:
        kinematic_pose[2] = translation.getSFVec3f()[2]
        translation.setSFVec3f(kinematic_pose)
        rotation.setSFRotation([0,0,1,kinematic_yaw])
        node.setVelocity([0.0]*6)
    else:
        kinematic_pose = list(translation.getSFVec3f())
        r = node.getOrientation()
        kinematic_yaw = math.atan2(r[3], r[0])
    if arm_direction and scan_state == 'idle':
        arm_position = min(0.30,max(0.,arm_position+arm_direction*0.05*dt))
        arm.setPosition(arm_position)


print('ViraBot repaired Arm: forward 8 cm/s, sideways 5 cm/s, 160 degree sweep; API/stabilization restored',flush=True)
last_tick = time.monotonic()
try:
    while robot.step(step) != -1:
        now = time.monotonic()
        dt = min(step/1000.0, max(0.0,now-last_tick))
        last_tick = now
        network()
        if now-last_command > COMMAND_TIMEOUT:
            stop()
            arm_direction=0
        # Keyboard is local fallback when ROS is disconnected.
        key=keyboard.getKey()
        if client is None:
            keys={ord('W'):'forward',ord('S'):'backward',ord('A'):'strafe_left',ord('D'):'strafe_right',32:'stop'}
            if key in keys:
                handle(keys[key])
        update_scan()
        move(dt)
        if now-last_telemetry >= 0.05:
            last_telemetry=now
            readings={s:distance(s) for s in sensors if scan_state=='idle' or s in ('front','rear')}
            send({'type':'sensors',**pose_snapshot(),**readings})
finally:
    stop()
    if client is not None:
        client.close()
    server.close()
