"""ROS 2 to ViraBot MegaPi. Only the dedicated manual topic can move hardware."""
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
                raw.publish(String(data=line))
                for k,v in telemetry(line).items():
                    pubs[k].publish(Float32(data=v))
            if len(buf)>4096:
                raise IOError('USB framing error')
            send(gate.expire(time.monotonic()))

        node.create_timer(.02,poll)
        node.create_subscription(String,'/virabot/pi_cmd',
            lambda msg: send(gate.command(msg.data,time.monotonic())),1)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if gate.seen > 0:
                send(['X'])
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
