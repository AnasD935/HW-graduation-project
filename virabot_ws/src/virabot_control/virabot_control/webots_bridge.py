import socket
import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Range
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def quaternion(m):
    # Row-major rotation matrix to normalized quaternion (x,y,z,w).
    trace=m[0]+m[4]+m[8]
    if trace>0:
        s=2*math.sqrt(1+trace)
        q=((m[7]-m[5])/s,(m[2]-m[6])/s,(m[3]-m[1])/s,s/4)
    elif m[0]>m[4] and m[0]>m[8]:
        s=2*math.sqrt(1+m[0]-m[4]-m[8])
        q=(s/4,(m[1]+m[3])/s,(m[2]+m[6])/s,(m[7]-m[5])/s)
    elif m[4]>m[8]:
        s=2*math.sqrt(1+m[4]-m[0]-m[8])
        q=((m[1]+m[3])/s,s/4,(m[5]+m[7])/s,(m[2]-m[6])/s)
    else:
        s=2*math.sqrt(1+m[8]-m[0]-m[4])
        q=((m[2]+m[6])/s,(m[5]+m[7])/s,s/4,(m[3]-m[1])/s)
    n=math.sqrt(sum(v*v for v in q))
    return tuple(v/n for v in q)


def set_quaternion(obj,q):
    obj.x,obj.y,obj.z,obj.w=q


def transform(stamp,parent,child,xyz,q):
    t=TransformStamped()
    t.header.stamp=stamp
    t.header.frame_id=parent
    t.child_frame_id=child
    t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,xyz)
    set_quaternion(t.transform.rotation,q)
    return t

DIRECTIONS = ('front','rear','left','right')
COMMANDS = {'forward','backward','left','right','strafe_left','strafe_right','forward_left','forward_right','backward_left','backward_right','stop','arm_up','arm_down','arm_stop'}

class WebotsBridge(Node):
    def __init__(self):
        super().__init__('webots_bridge')
        self.declare_parameter('webots_ip','172.30.144.1')
        self.declare_parameter('webots_port',8765)
        self.client=None
        self.rx=b''
        self.tx=b''
        self.next_connect=0.
        self.create_subscription(String,'/virabot/motor_cmd',self.command_callback,10)
        self.create_subscription(String,'/virabot/scan_cmd',self.scan_callback,10)
        self.sensors={s:self.create_publisher(Range,f'/virabot/sensors/{s}',10) for s in DIRECTIONS}
        self.radar={s:self.create_publisher(String,f'/virabot/radar/{s}',10) for s in ('left','right')}
        self.radar_ranges={s:self.create_publisher(Range,f'/virabot/radar/{s}/range',10) for s in ('left','right')}
        self.odom=self.create_publisher(Odometry,'/odom',10)
        self.tf=TransformBroadcaster(self)
        self.static_tf=StaticTransformBroadcaster(self)
        self.static_sent=False
        self.previous_pose=None
        self.status=self.create_publisher(String,'/virabot/scan_status',10)
        self.create_timer(.02,self.loop)
        self.get_logger().info('Waiting for Webots connection')

    def disconnect(self):
        if self.client is not None:
            self.client.close()
        self.client=None
        self.rx=self.tx=b''
        self.next_connect=time.monotonic()+1.
        self.previous_pose=None
        self.static_sent=False
        self.get_logger().warning('Disconnected from Webots')

    def queue(self,command):
        if self.client is None:
            self.get_logger().warning('Webots is not connected')
            return
        self.tx+=(command+'\n').encode()
        if len(self.tx)>4096:
            self.disconnect()

    def command_callback(self,msg):
        command=msg.data.strip().lower()
        if command in COMMANDS:
            self.queue(command)

    def scan_callback(self,msg):
        command=msg.data.strip().lower()
        if command in ('scan','scan_cancel'):
            self.queue(command)

    def loop(self):
        if self.client is None:
            if time.monotonic()<self.next_connect:
                return
            self.next_connect=time.monotonic()+1.
            try:
                self.client=socket.create_connection((self.get_parameter('webots_ip').value,self.get_parameter('webots_port').value),timeout=.2)
                self.client.setblocking(False)
                self.get_logger().info('Connected to Webots')
            except OSError:
                self.client=None
            return
        try:
            if self.tx:
                try:
                    n=self.client.send(self.tx)
                    self.tx=self.tx[n:]
                except BlockingIOError:
                    pass
            try:
                data=self.client.recv(4096)
            except BlockingIOError:
                return
            if not data:
                self.disconnect()
                return
            self.rx+=data
            while b'\n' in self.rx:
                line,self.rx=self.rx.split(b'\n',1)
                try:
                    msg=json.loads(line.decode())
                    if isinstance(msg,dict):
                        self.process(msg)
                except (ValueError,TypeError):
                    self.get_logger().warning('Invalid Webots message')
            if len(self.rx)>16384:
                self.disconnect()
        except OSError:
            self.disconnect()

    def process(self,msg):
        kind=msg.get('type')
        if kind=='scan_status':
            self.status.publish(String(data=json.dumps(msg)))
            self.get_logger().info(f"Scan {msg.get('scan_id')}: {msg.get('state')}")
        elif kind=='radar':
            for side in self.radar:
                self.radar[side].publish(String(data=json.dumps({'scan_id':msg.get('scan_id'),'measurements':msg.get(side,[])})))
            self.get_logger().info('Radar scan received')
        elif kind in ('sensors','radar_sample'):
            if 'robot_pose' not in msg or 'sensor_poses' not in msg:
                return
            stamp=self.get_clock().now().to_msg()
            self.publish_pose(msg,stamp)
            pubs=self.sensors if kind=='sensors' else self.radar_ranges
            for side,pub in pubs.items():
                try:
                    value=float(msg.get(side))
                except (ValueError,TypeError):
                    continue
                if not math.isfinite(value) or not .02<=value<=2.:
                    continue
                reading=Range()
                reading.header.stamp=stamp
                reading.header.frame_id=f'{side}_distance_sensor'
                reading.radiation_type=Range.ULTRASOUND
                reading.field_of_view=.523599
                reading.min_range=.02
                reading.max_range=2.
                reading.range=value
                pub.publish(reading)

    def publish_pose(self,msg,stamp):
        x,y,yaw=map(float,msg['robot_pose'])
        sim_time=float(msg['sim_time'])
        q=(0.,0.,math.sin(yaw/2),math.cos(yaw/2))
        dynamic=[transform(stamp,'odom','base_link',(x,y,0.),q)]
        fixed=[]
        for side,pose in msg['sensor_poses'].items():
            t=transform(stamp,'base_link',f'{side}_distance_sensor',pose['xyz'],quaternion(pose['matrix']))
            if side in ('front','rear'):
                fixed.append(t)
            else:
                dynamic.append(t)
        if not self.static_sent and len(fixed)==2:
            self.static_tf.sendTransform(fixed)
            self.static_sent=True
        self.tf.sendTransform(dynamic)
        od=Odometry()
        od.header.stamp=stamp
        od.header.frame_id='odom'
        od.child_frame_id='base_link'
        od.pose.pose.position.x=x
        od.pose.pose.position.y=y
        set_quaternion(od.pose.pose.orientation,q)
        if self.previous_pose is not None:
            px,py,pyaw,pt=self.previous_pose
            dt=sim_time-pt
            if dt>1e-6:
                vx,vy=(x-px)/dt,(y-py)/dt
                od.twist.twist.linear.x=math.cos(yaw)*vx+math.sin(yaw)*vy
                od.twist.twist.linear.y=-math.sin(yaw)*vx+math.cos(yaw)*vy
                delta=yaw-pyaw
                od.twist.twist.angular.z=math.atan2(math.sin(delta),math.cos(delta))/dt
        if self.previous_pose is None or sim_time!=self.previous_pose[3]:
            self.previous_pose=(x,y,yaw,sim_time)
        self.odom.publish(od)

def main(args=None):
    rclpy.init(args=args)
    node=WebotsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.client is not None:
            node.client.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()
