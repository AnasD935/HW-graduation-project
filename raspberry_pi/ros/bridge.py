"""ROS 2 USB owner and supervised single-pot controller."""
import math
import sys
import time

COMMANDS = {x: 'W '+x for x in ('forward','backward','left','right','strafe_left','strafe_right')}
COMMANDS.update(arm_up='A up', arm_down='A down', stop='X', arm_stop='X',
                pump_on='P ON', pump_off='P OFF', scan='SCAN', center='CENTER',
                home='HOME', soil='SOIL', radar='RADAR', dist='DIST')


def telemetry(line):
    parts = line.split()
    if len(parts) != 5 or parts[:2] != ['TELEM','WATER'] or parts[3] != 'BATTERY_V':
        return {}
    result = {}
    for key, raw, limit in [('water_level',parts[2],100), ('battery_v',parts[4],30)]:
        try:
            n = float(raw)
        except ValueError:
            continue
        if math.isfinite(n) and 0 <= n <= limit:
            result[key] = n
    return result


class Gate:
    def __init__(self):
        self.seen = -100
        self.pump = False
        self.motion = None
        self.until = 0

    def observe(self, line, now):
        if line in ('ID VIRABOT_PI_1 0','ID VIRABOT_PI_1 1'):
            self.seen = now
            self.pump = line.endswith('1')

    def command(self, name, now):
        if now-self.seen > 2.5:
            self.motion = None
            return []
        wire = COMMANDS.get(name,'X')
        if wire == 'P ON' and not self.pump:
            wire = 'X'
        moving = wire.startswith(('A ','W '))
        out = ['X'] if self.motion and self.motion != wire and wire != 'X' else []
        self.motion = wire if moving else None
        self.until = now + .32
        return out + [wire]

    def expire(self, now):
        if self.motion and (now >= self.until or now-self.seen > 2.5):
            self.motion = None
            return ['X']
        return []


def json_op(data):
    import json
    try:
        return json.loads(data).get("op")
    except (ValueError,AttributeError):
        return None


def main():
    import serial
    import rclpy
    from std_msgs.msg import String, Float32
    port = sys.argv[1]
    rclpy.init(args=[])
    node = rclpy.create_node('virabot_pi')
    raw = node.create_publisher(String,'/virabot/mega',10)
    pubs = {k:node.create_publisher(Float32,'/virabot/'+k,1) for k in ('water_level','battery_v')}
    gate = Gate()
    with serial.Serial(port,115200,timeout=0,write_timeout=.1,exclusive=True) as usb:
        def send(lines):
            for line in lines:
                data = (line+'\n').encode('ascii')
                if usb.write(data) != len(data):
                    raise IOError('short USB write')

        from station import Station
        import sqlite3, os
        station=mission=None
        status=node.create_publisher(String,"/virabot/station/state",1)
        if os.getenv("VIRABOT_STATION")=="1":
            db=sqlite3.connect("file:/data/virabot.db?mode=rw",uri=True,timeout=.15)
            station=Station(db,lambda line:send([line]))
            def request(msg):
                now=time.monotonic()
                if mission and (mission.m.active or mission.m.locked):
                    if json_op(msg.data)=="stop":mission.m.stop("Station stop")
                    return
                if gate.motion and json_op(msg.data)!="stop":
                    return
                station.command(msg.data,now)
                if station.cycle.active or station.cycle.fault:
                    gate.motion=None
            node.create_subscription(String,"/virabot/station/request",request,1)
            node.create_timer(.3,lambda:status.publish(String(data=station.status(time.monotonic()))))

        def manual(msg):
            if mission and (mission.m.active or mission.m.locked):
                if msg.data in ("stop","arm_stop","pump_off"):mission.m.stop("Manual stop")
                return
            if station and (station.cycle.active or station.cycle.fault):
                if msg.data in ("stop","arm_stop","pump_off"):
                    station.cycle.stop("Manual stop")
                return
            if msg.data in ("forward","backward","strafe_left","strafe_right"):
                side={"forward":0,"strafe_left":1,"strafe_right":2,"backward":3}[msg.data]
                if time.monotonic()-ranges[0]>.75 or not ranges[1][side]>clearance[0]:
                    send(["X"])
                    raw.publish(String(data="ERR obstacle or stale range"))
                    return
            send(gate.command(msg.data,time.monotonic()))

        ranges=[-100,[0]*4]
        clearance=[25]
        if station:
            try:
                import json
                from controller import validate
                clearance[0]=validate(json.loads(station.approval.read_text()))["stop"]
            except (OSError,ValueError,TypeError):
                pass
        if station:
            from mission_port import MissionPort
            mission=MissionPort(node,String,station,gate,ranges,send)
        buf = bytearray()
        def poll():
            buf.extend(usb.read(4096))
            while b'\n' in buf:
                i = buf.index(10)
                line = buf[:i].decode('ascii','replace').strip()
                del buf[:i+1]
                now = time.monotonic()
                if line.startswith('ID ') and now-gate.seen > 2.5:
                    gate.observe(line,now)
                    if gate.seen == now:
                        send(['X'])
                        node.get_logger().info('MegaPi online')
                else:
                    gate.observe(line,now)
                if line.startswith("SENS "):
                    try:
                        values=list(map(float,line.split()[1:]))
                        if len(values)==4 and all(math.isfinite(n) and n<=500 for n in values):
                            ranges[:]=[now,values]
                    except ValueError:
                        pass
                if station:
                    if mission:mission.m.receive(line,now)
                    station.cycle.receive(line,now)
                raw.publish(String(data=line))
                for k,v in telemetry(line).items():
                    pubs[k].publish(Float32(data=v))
            if len(buf)>4096:
                raise IOError('USB framing error')
            if mission:mission.tick(time.monotonic())
            if station: station.cycle.tick(time.monotonic())
            send(gate.expire(time.monotonic()))

        node.create_timer(.02,poll)
        node.create_subscription(String,'/virabot/pi_cmd',
            manual,1)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if station and station.cycle.active:
                station.cycle.stop("Controller shutdown")
            if gate.seen > 0:
                send(['X'])
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
