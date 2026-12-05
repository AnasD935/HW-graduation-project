"""ViraBot: VFH+ local navigation, holonomic adaptation (simulation).
Reference: Ulrich & Borenstein, ICRA 1998, DOI 10.1109/ROBOT.1998.677362.
Independent Python implementation of histogram stages; not upstream ROS1 code.
Rectangular finite-horizon mask replaces the original circular steering arcs.
Two offset side sonars, fixed front/rear sonar, relative odometry. No SLAM.
Finite nominal hit geometry and approximate sonar observation evidence, not a
certified free-space map. Never run on physical hardware without validation.
Uses aggregate radar protocol of the existing Arm.py / webots_bridge.py.
"""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy._rclpy_pybind11 import RCLError
from std_msgs.msg import String
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry

SIDES = ('front','rear','left','right')
VECTORS = {'forward':(1,0),'backward':(-1,0),'strafe_left':(0,1),'strafe_right':(0,-1)}
DEST = {'forward':'front','backward':'rear','strafe_left':'left','strafe_right':'right'}
OPPOSITE = {'front':'backward','rear':'forward','left':'strafe_right','right':'strafe_left'}


def local_delta(origin, pose):
    x,y,a=origin
    dx,dy=pose[0]-x,pose[1]-y
    c,s=math.cos(a),math.sin(a)
    return dx*c+dy*s,-dx*s+dy*c,math.atan2(math.sin(pose[2]-a),math.cos(pose[2]-a))



# VFH+ core: quantized certainty grid -> primary polar histogram ->
# hysteretic binary histogram -> holonomic swept-footprint mask -> cost.
# A finite lookahead avoids interpreting a distant side wall as an infinite
# barrier. Sonar endpoint certainty is approximate; zero density is not proof
# that unknown space is free.
class VFHPlus:
    SECTORS = 72
    CELL = .02
    LOW, HIGH = .65, 1.20
    RADIUS = 2.0
    ANGLES = {'forward':0, 'strafe_left':18, 'backward':36, 'strafe_right':54}

    def __init__(self):
        self.binary = [False]*self.SECTORS
        self.primary = [0.]*self.SECTORS
        self.previous = 0
        self.grid = {}

    @staticmethod
    def angular_distance(a,b):
        d=abs(a-b)%72
        return min(d,72-d)

    @staticmethod
    def hit_distance(x,y,vx,vy,hl,hw):
        # Ray vs Minkowski-expanded occupied cell. Returns first center
        # displacement which would overlap it, for a fixed-heading rectangle.
        lo,hi=0.,float('inf')
        for p,v,h in ((x,vx,hl),(y,vy,hw)):
            if abs(v)<1e-10:
                if abs(p)>h: return float('inf')
                continue
            a,b=sorted(((p-h)/v,(p+h)/v))
            lo=max(lo,a); hi=min(hi,b)
            if lo>hi: return float('inf')
        return lo if hi>=0 else float('inf')

    def update(self, points, hl=.255, hw=.20, horizon=.06, reset=False):
        # Deduplicate correlated interpolated hits. Cap certainty; do not
        # manufacture certainty by repeatedly processing the same scan.
        grid={}
        for x,y in points:
            if not math.isfinite(x+y) or math.hypot(x,y)>self.RADIUS: continue
            key=(round(x/self.CELL),round(y/self.CELL))
            grid[key]=min(3,grid.get(key,0)+1)
        self.grid=grid
        self.primary=[0.]*72
        # VFH+ magnitude c^2 (a-b*d^2), scaled to [1,2] over active radius.
        # Enlarge each obstacle by the rectangular footprint, rather than a
        # circumscribed disk which would reject valid straight narrow aisles.
        for (ix,iy),c in grid.items():
            x,y=ix*self.CELL,iy*self.CELL
            d2=x*x+y*y
            weight=c*c*max(0.,2.-d2/self.RADIUS**2)
            for k in range(72):
                a=k*math.tau/72
                vx,vy=math.cos(a),math.sin(a)
                # A rectangle may already touch a margin. Permit escape away
                # from it (never permit moving through the physical body).
                inside=abs(x)<=hl+self.CELL/2 and abs(y)<=hw+self.CELL/2
                body=abs(x)<=.225+self.CELL/2 and abs(y)<=.17+self.CELL/2
                away=(abs(x)>.225+self.CELL/2 and x*vx<0) or (abs(y)>.17+self.CELL/2 and y*vy<0)
                if inside and not body and away: continue
                if self.hit_distance(x,y,vx,vy,hl+self.CELL/2,hw+self.CELL/2)<=horizon:
                    self.primary[k]+=weight
        if reset: self.binary=[False]*72
        for k,h in enumerate(self.primary):
            if h>=self.HIGH: self.binary[k]=True
            elif h<=self.LOW: self.binary[k]=False
        return self.primary

    def choose(self, allowed, clearance, preferred=0, committed=None, gap_bonus=None):
        # Only four cardinal commands are feasible. The original VFH+ cost
        # penalizes deviation from goal, heading and previous direction.
        # Here heading is the fixed forward direction; side commitment and
        # usable travel are added for event-driven obstacle search.
        gap_bonus=gap_bonus or {}
        candidates=[]
        for cmd in allowed:
            k=self.ANGLES[cmd]
            if self.binary[k]: continue
            cost=(5*self.angular_distance(k,preferred)+
                  2*self.angular_distance(k,0)+
                  2*self.angular_distance(k,self.previous))
            cost-=30*min(2.,clearance.get(cmd,0.))
            cost-=gap_bonus.get(cmd,0.)
            if cmd==committed: cost-=45
            candidates.append((cost,cmd))
        if not candidates: return None
        cmd=min(candidates)[1]
        self.previous=self.ANGLES[cmd]
        return cmd

    def summary(self):
        return ' '.join(f'{cmd}={self.primary[k]:.1f}/{"BLOCK" if self.binary[k] else "OPEN"}' for cmd,k in self.ANGLES.items())


class ObstacleAvoidance(Node):
    HW, HL = 0.20, 0.255  # 34 x 45 cm body + 3 cm margin
    FRONT_STOP, REAR_STOP = 0.13, 0.12
    SIDE_STOP, CORNER_STOP = 0.075, 0.05
    FORWARD_SIDE_STOP = 0.047
    ALIGN_SIDE_STOP = 0.052
    ALIGN_STOP_BUFFER = 0.005
    PREDICT = 0.025
    PASSAGE_LOOKAHEAD = 0.25
    GAP_RESOLUTION = 0.01
    GAP_PADDING = 0.015
    OBSERVATION_BUFFER = 0.025
    MIN_MOVE = 0.025
    PASSAGE_HALF_WIDTH = 0.20  # 34 cm body + 3 cm each side
    RANGE_LIMIT = 2.0
    HALF_FOV = math.radians(15)
    EDGE_JUMP = 0.08
    MAX_SEARCH = 3.0
    RECOVERY_TRIGGER, RECOVERY_TARGET = 0.055, 0.08
    RECOVERY_MAX = 0.06
    SENSOR_TIMEOUT = 0.5
    SCAN_TIMEOUT = 120.0
    SAMPLES = 17
    # Front sonar is fixed: a clear reading is a sample of the opening,
    # never permission to enter. Required measured span includes edge guards.
    GAP_CLEAR_FRONT = 0.22
    EDGE_GUARD = 0.015  # preferred edge allowance
    BORDERLINE_EDGE_GUARD = 0.005  # simulation only; still requires scan and centering
    DATA_HOLD_TIMEOUT = 5.0
    MAX_CLEAR_SAMPLE_SPACING = 0.05
    EDGE_CONFIRM = 3
    OPEN_ENDED_SPAN = 0.80
    CENTER_TOL = 0.012
    MIN_CENTER_TOL = 0.003
    MAX_CENTER_RETRIES = 2

    def __init__(self):
        super().__init__('obstacle_avoidance')
        self.motor_pub=self.create_publisher(String,'/virabot/motor_cmd',10)
        self.scan_pub=self.create_publisher(String,'/virabot/scan_cmd',10)
        self.subs=[]
        for side in SIDES:
            self.subs.append(self.create_subscription(Range,f'/virabot/sensors/{side}',lambda m,s=side:self.sensor(m,s),10))
        for side in ('left','right'):
            self.subs.append(self.create_subscription(String,f'/virabot/radar/{side}',lambda m,s=side:self.radar(m,s),10))
        self.subs.append(self.create_subscription(String,'/virabot/scan_status',self.status,10))
        self.subs.append(self.create_subscription(Odometry,'/odom',self.odom,10))
        self.d={}; self.times={}; self.stamps={}
        self.pose=None; self.odom_time=0.0
        self.state='WAIT_DATA'; self.state_time=time.monotonic()
        self.command='stop'; self.last_command=None
        self.scan_points=[]; self.scan_rays=[]
        self.scan_id=None; self.scan_parts={}; self.scan_done=False
        self.scan_reason='INITIAL'; self.scan_count=0; self.scan_retries=0
        self.scan_origin=None; self.last_finished_id=None
        self.motion_origin=None; self.best_progress=0.; self.progress_time=0.
        self.last_log=0.; self.last_geometry=None
        self.recovery_side=None; self.recovery_attempts=0
        self.stall_retries=0
        self.hold_pose=None
        self.vfh=VFHPlus()
        self.reset_avoidance()
        self.create_timer(.05,self.loop)
        self.log('ViraBot VFH+ repaired; forward 8 cm/s, sideways 5 cm/s; adaptive center tolerance; 160 degrees / 17 samples per side')

    def log(self,msg):
        self.get_logger().info(msg)

    def transition(self,state):
        self.log(f'{self.state} -> {state}')
        self.state=state; self.state_time=time.monotonic()

    def motor(self,command):
        if not self.context.ok():
            return
        try:
            self.motor_pub.publish(String(data=command))
        except RCLError:
            if self.context.ok(): raise
            return
        if command!=self.last_command:
            self.log('Motor: '+command)
            self.last_command=command

    def stop(self):
        self.command='stop'; self.motor('stop')

    def blocked(self,reason):
        self.stop(); self.get_logger().warning(reason); self.transition('BLOCKED')

    def reset_avoidance(self):
        self.side=None; self.origin=None; self.saved_front=None
        self.edge_count=0; self.edge_armed=True
        self.search_total=0.; self.search_last=None; self.switches=0
        self.travel_target=None; self.failed_targets=[]
        self.gap_target_pose=None
        self.reset_width_measurement(False)

    def reset_width_measurement(self, seen_wall=False):
        self.seen_wall=seen_wall
        self.first_clear=None; self.last_clear=None
        self.clear_count=0; self.block_count=0
        self.window=None; self.center_y=None
        self.block_start=None
        self.center_retries=0

    def clear_threshold(self):
        return max(self.GAP_CLEAR_FRONT, (self.saved_front or 0.)+self.EDGE_JUMP)

    def lateral_position(self):
        return local_delta(self.origin,self.pose)[1]

    def measured_window(self):
        if self.first_clear is None or self.last_clear is None or self.clear_count<self.EDGE_CONFIRM:
            return None
        lo,hi=sorted((self.first_clear,self.last_clear))
        # Keep the physical footprint fixed. Reserve only the amount of
        # centering error that this measured interval can accommodate.
        # Every accepted span keeps at least 5 mm edge guard per side and
        # 3 mm of centering room on either side. Radar verification remains mandatory.
        for guard,tol in ((self.EDGE_GUARD,self.CENTER_TOL),
                          (self.BORDERLINE_EDGE_GUARD,self.MIN_CENTER_TOL)):
            if hi-lo>=2*(self.HW+guard+tol)-1e-9:
                return (lo+guard,hi-guard)
        return None

    def center_tolerance(self):
        if self.window is None or self.center_y is None:
            return self.MIN_CENTER_TOL
        lo,hi=self.window
        slack=min(self.center_y-lo-self.HW,hi-self.center_y-self.HW)
        return max(0.,min(self.CENTER_TOL,slack))

    def centered_in_window(self):
        if self.window is None or self.center_y is None:
            return False
        y=self.lateral_position(); lo,hi=self.window
        return (lo+self.HW-1e-9<=y<=hi-self.HW+1e-9 and
                abs(y-self.center_y)<=self.center_tolerance()+1e-9)

    def moving(self):
        return self.state in ('FORWARD','SEARCH_OPENING','RECOVERY','ALIGN_OPENING')

    def ready(self):
        now=time.monotonic()
        return self.pose is not None and now-self.odom_time<self.SENSOR_TIMEOUT and all(s in self.d and now-self.times[s]<self.SENSOR_TIMEOUT for s in SIDES)

    def stale_sources(self):
        now=time.monotonic()
        stale=[s for s in SIDES if s not in self.d or now-self.times.get(s,0.)>=self.SENSOR_TIMEOUT]
        if self.pose is None or now-self.odom_time>=self.SENSOR_TIMEOUT:
            stale.append('odom')
        return stale

    def data_hold(self,reason):
        # Never continue moving without valid data. A transient interruption
        # can recover after stopping, fresh readings and a fresh radar scan.
        if self.state=='DATA_HOLD': return
        self.stop()
        self.hold_pose=self.pose
        self.get_logger().warning('DATA HOLD: '+reason+'; stale='+','.join(self.stale_sources()))
        # A partial measured opening cannot bridge unobserved travel.
        # A completed interval can be retained only with continuous pose.
        if self.origin is not None and self.window is None:
            self.reset_width_measurement(self.seen_wall)
        self.transition('DATA_HOLD')

    def sensor(self,msg,side):
        stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        if stamp!=(0,0) and stamp<=self.stamps.get(side,(-1,-1)):
            return
        self.stamps[side]=stamp
        d=float(msg.range)
        if not math.isfinite(d) or not msg.min_range<=d<=msg.max_range:
            self.d.pop(side,None)
            if self.moving(): self.data_hold('INVALID_'+side)
            return
        self.d[side]=d; self.times[side]=time.monotonic()
        if not self.moving(): return
        if not self.ready():
            self.data_hold('Missing live data'); return
        if self.command=='forward' and side=='front' and d<=self.FRONT_STOP:
            self.log(f'FRONT STOP: {d*100:.1f} cm')
            self.request_scan('FRONT_OBSTACLE'); return
        if self.state=='ALIGN_OPENING' and self.centered_in_window():
            self.enter_measured_gap(self.points()); return
        if not self.direction_clear(self.command):
            if self.state=='ALIGN_OPENING': self.retry_center('alignment live safety '+side,self.points())
            else: self.request_scan('LIVE_SAFETY_'+side)
            return
        if side=='front' and self.state=='SEARCH_OPENING':
            self.track_edge(d)

    def odom(self,msg):
        p=msg.pose.pose.position; q=msg.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        pose=(float(p.x),float(p.y),yaw)
        if not all(map(math.isfinite,pose)): return
        if self.origin is not None and self.search_last is not None:
            self.search_total+=math.hypot(pose[0]-self.search_last[0],pose[1]-self.search_last[1])
            self.search_last=pose
        self.pose=pose; self.odom_time=time.monotonic()

    def request_scan(self,reason):
        if self.state in ('STOPPING','SCANNING','RETRY_SCAN','BLOCKED'): return
        self.stop(); self.scan_reason=reason; self.scan_retries=0
        self.edge_count=0
        self.log('SCAN REQUEST: '+reason); self.transition('STOPPING')

    def start_scan(self):
        if self.pose is None or time.monotonic()-self.odom_time>=self.SENSOR_TIMEOUT:
            self.blocked('No fresh odometry before scan'); return
        self.stop(); self.scan_count+=1
        self.scan_id=None; self.scan_parts={}; self.scan_done=False; self.scan_origin=self.pose
        self.log(f'FULL RADAR SCAN #{self.scan_count}: {self.scan_reason}')
        self.transition('SCANNING'); self.scan_pub.publish(String(data='scan'))

    def retry_scan(self,reason):
        self.stop(); self.get_logger().warning('SCAN FAILURE: '+reason)
        if self.scan_retries>=1:
            self.blocked('Radar failed after one retry: '+reason); return
        self.scan_retries+=1
        self.scan_pub.publish(String(data='scan_cancel'))
        self.transition('RETRY_SCAN')

    def status(self,msg):
        try: data=json.loads(msg.data)
        except (ValueError,TypeError): return
        if self.state!='SCANNING': return
        state=data.get('state'); sid=data.get('scan_id')
        if state=='scanning' and sid!=self.last_finished_id:
            self.scan_id=sid
        elif state=='complete' and sid==self.scan_id and sid is not None:
            self.scan_done=True
        elif state in ('failed','busy','canceled','cancelled') and (sid==self.scan_id or self.scan_id is None):
            self.retry_scan(str(data.get('reason',state)))

    def radar(self,msg,side):
        if self.state!='SCANNING': return
        try: data=json.loads(msg.data)
        except (ValueError,TypeError): return
        sid=data.get('scan_id')
        if sid is None or sid==self.last_finished_id: return
        if self.scan_id is not None and sid!=self.scan_id: return
        self.scan_parts[side]=(sid,data.get('measurements',[]))

    @staticmethod
    def wrap(a):
        return math.atan2(math.sin(a),math.cos(a))

    def finish_scan(self):
        # All stored geometry is relative to this sweep, not greenhouse coordinates.
        # Do not turn one broad sonar return into five simultaneous solid obstacles.
        # Use nominal endpoints, with finite links only between coherent neighbors.
        points=[]; rays=[]; counts={}
        try:
            for side in ('left','right'):
                sid,samples=self.scan_parts[side]
                if sid!=self.scan_id or len(samples)!=self.SAMPLES:
                    raise ValueError(f'{side}: expected {self.SAMPLES} samples, got {len(samples)}')
                counts[side]=len(samples); previous=None
                for m in samples:
                    d=float(m['range_m']); sx,sy,_=map(float,m['xyz'])
                    angle=float(m['bearing']); pose=tuple(map(float,m['robot_pose']))
                    if not all(map(math.isfinite,(d,sx,sy,angle,*pose))) or not .02<=d<=2.:
                        raise ValueError('Invalid radar reading')
                    dx,dy,da=local_delta(self.scan_origin,pose)
                    if math.hypot(dx,dy)>.015 or abs(da)>math.radians(2):
                        raise ValueError('Robot moved during sweep')
                    c,ss=math.cos(da),math.sin(da)
                    ox,oy=dx+sx*c-sy*ss,dy+sx*ss+sy*c
                    a=self.wrap(angle+da)
                    rays.append((ox,oy,a,d))
                    if d>=1.99:
                        previous=None; continue
                    hit=(ox+d*math.cos(a),oy+d*math.sin(a))
                    points.append(hit)
                    if previous is not None:
                        old,old_d,old_a=previous
                        separation=math.dist(old,hit)
                        # Never connect across a depth jump or large separation.
                        if abs(d-old_d)<=.12 and separation<=.16 and abs(self.wrap(a-old_a))<=math.radians(18):
                            n=max(1,math.ceil(separation/.01))
                            points.extend((old[0]+(hit[0]-old[0])*i/n,old[1]+(hit[1]-old[1])*i/n) for i in range(1,n))
                    previous=(hit,d,a)
        except (KeyError,ValueError,TypeError,OverflowError) as e:
            self.retry_scan(str(e)); return
        if self.pose is None or math.hypot(*local_delta(self.scan_origin,self.pose)[:2])>.01:
            self.retry_scan('Robot moved during scan'); return
        self.scan_points=points; self.scan_rays=rays; self.last_finished_id=self.scan_id
        self.log(f'SCAN COMPLETE id={self.scan_id}, samples={counts}, finite points={len(points)}')
        self.transition('SETTLING')

    def fixed_rays(self):
        # Mounting coordinates of our centered sensors in ROS base axes.
        geometry={'front':(.230,0.,0.),'rear':(-.210,0.,math.pi),
                  'left':(0.,.155,math.pi/2),'right':(0.,-.155,-math.pi/2)}
        return [(x,y,a,self.d[s]) for s,(x,y,a) in geometry.items() if s in self.d]

    def remember_fixed(self):
        # Include the fixed front beam in the sweep: it never rotates.
        dx,dy,a=local_delta(self.scan_origin,self.pose); c,ss=math.cos(a),math.sin(a)
        for x,y,angle,d in self.fixed_rays():
            ox,oy=dx+x*c-y*ss,dy+x*ss+y*c; bearing=self.wrap(angle+a)
            self.scan_rays.append((ox,oy,bearing,d))
            if d<1.99:
                # A finite front/rear beam arc is used for immediate obstacle evidence.
                # Do not extend the return into an infinite wall.
                offsets=(0.,)
                self.scan_points.extend((ox+d*math.cos(bearing+o),oy+d*math.sin(bearing+o)) for o in offsets)

    def points(self):
        if self.scan_origin is None: return []
        x,y,a=local_delta(self.scan_origin,self.pose); c,ss=math.cos(a),math.sin(a)
        return [((px-x)*c+(py-y)*ss,-(px-x)*ss+(py-y)*c) for px,py in self.scan_points]

    def rays(self):
        out=self.fixed_rays()
        if self.scan_origin is None: return out
        x,y,a=local_delta(self.scan_origin,self.pose); c,ss=math.cos(a),math.sin(a)
        out.extend(((px-x)*c+(py-y)*ss,-(px-x)*ss+(py-y)*c,self.wrap(b-a),d) for px,py,b,d in self.scan_rays)
        return out

    def observed(self,x,y,rays):
        # Approximate beam evidence, NOT proof of empty volume: sonar can miss objects.
        for ox,oy,a,d in rays:
            dx,dy=x-ox,y-oy
            if .02<=math.hypot(dx,dy)<=d-self.OBSERVATION_BUFFER and abs(self.wrap(math.atan2(dy,dx)-a))<=self.HALF_FOV:
                return True
        return False

    def gap_evidence(self,shift,rays):
        # Require evidence at the center and both sides of the entrance, past
        # the short stopping zone. Unknown lanes must not count as open gaps.
        return self.gap_evidence_level(shift,rays)==3

    def gap_evidence_level(self,shift,rays):
        x=self.HL+self.PASSAGE_LOOKAHEAD
        observed=[self.observed(x,shift+off,rays) for off in (-self.HW+.02,0.,self.HW-.02)]
        # A candidate may be aligned for verification with partial support,
        # but forward entry requires all three lanes plus the live checks.
        return sum(observed) if observed[1] else 0

    def direction_clear(self,cmd,alignment=None):
        if not self.ready() or cmd not in VECTORS: return False
        d=self.d
        if cmd=='forward': return d['front']>self.FRONT_STOP and min(d['left'],d['right'])>self.FORWARD_SIDE_STOP
        if cmd=='backward': return d['rear']>self.REAR_STOP and min(d['left'],d['right'])>self.FORWARD_SIDE_STOP
        if alignment is None: alignment=(getattr(self,'state',None)=='ALIGN_OPENING')
        limit=self.ALIGN_SIDE_STOP if alignment else self.SIDE_STOP
        return d[DEST[cmd]]>limit and min(d['front'],d['rear'])>self.CORNER_STOP

    def path_clear(self,cmd,distance,points,passage=False,recovery=False):
        vx,vy=VECTORS[cmd]; dx,dy=vx*distance,vy*distance
        hw=self.PASSAGE_HALF_WIDTH if passage else self.HW; hl=self.HL
        xmin,xmax=-hl+min(0.,dx),hl+max(0.,dx)
        ymin,ymax=-hw+min(0.,dy),hw+max(0.,dy)
        for px,py in points:
            if not (xmin<=px<=xmax and ymin<=py<=ymax): continue
            # Only allow moving away from a point in the margin, never from physical overlap.
            inside=abs(px)<=hl and abs(py)<=hw
            body=abs(px)<=.225 and abs(py)<=.17
            away=(vx>0 and px<-.225) or (vx<0 and px>.225) or (vy>0 and py<-.17) or (vy<0 and py>.17)
            if recovery and inside and not body and away: continue
            self.last_geometry=(round(px,3),round(py,3),cmd,round(distance,3))
            return False
        return True

    def motion_clear(self,cmd,points,recovery=False,alignment=None,distance=None):
        horizon=self.PREDICT if distance is None else min(self.PREDICT,max(0.,distance)+self.ALIGN_STOP_BUFFER)
        return self.direction_clear(cmd,alignment=alignment) and self.path_clear(cmd,horizon,points,recovery=recovery)

    def start_motion(self,cmd,state,points):
        if not self.motion_clear(cmd,points,recovery=state in ('RECOVERY','ALIGN_OPENING','SEARCH_OPENING'),alignment=(state=='ALIGN_OPENING'),distance=self.travel_target if state=='ALIGN_OPENING' else None):
            self.blocked(f'Movement rejected: {cmd}, point={self.last_geometry}, sensors={self.d}'); return
        self.command=cmd; self.motion_origin=self.pose; self.best_progress=0.; self.progress_time=time.monotonic()
        self.transition(state); self.motor(cmd)

    def search_budget(self):
        return max(0.,self.MAX_SEARCH-self.search_total)

    def usable(self,side,points):
        cmd='strafe_'+side
        if not self.direction_clear(cmd): return 0.
        limit=min(self.d[side]-self.SIDE_STOP-self.PREDICT,
                  self.RANGE_LIMIT-self.SIDE_STOP-self.PREDICT,self.search_budget())
        best=0.
        for i in range(1,int(max(0.,limit)/self.GAP_RESOLUTION+1e-9)+1):
            dist=i*self.GAP_RESOLUTION
            if not self.path_clear(cmd,dist+self.PREDICT,points,recovery=True): break
            best=dist
        return best

    def opening_margins(self,points,shift=0.):
        left=right=float('inf')
        for x,y in points:
            if -self.HL<=x<=self.HL+self.PASSAGE_LOOKAHEAD:
                y-=shift
                if y>=0: left=min(left,y-.17)
                if y<=0: right=min(right,-y-.17)
        return left,right

    def gap_options(self,points,rays,scores):
        """Enumerate all reachable lateral offsets, including 0, then group bands.
        Geometry uses the full swept rectangular footprint, not a radial maximum.
        A point-free but unobserved corridor is not a confirmed opening.
        """
        valid=[]
        lo=-int(scores['right']/self.GAP_RESOLUTION+1e-8)
        hi=int(scores['left']/self.GAP_RESOLUTION+1e-8)
        for i in range(lo,hi+1):
            shift=i*self.GAP_RESOLUTION
            if 0<abs(shift)<self.MIN_MOVE: continue
            if i==0 and not self.direction_clear('forward'): continue
            if i and self.failed_target_near(shift): continue
            shifted=[(x,y-shift) for x,y in points]
            if not self.path_clear('forward',self.PASSAGE_LOOKAHEAD,shifted,passage=True): continue
            level=self.gap_evidence_level(shift,rays)
            if level<2: continue
            margins=self.opening_margins(points,shift)
            valid.append((i,shift,margins,level))
        bands=[]
        for row in valid:
            if not bands or row[0]!=bands[-1][-1][0]+1 or row[3]!=bands[-1][-1][3]: bands.append([])
            bands[-1].append(row)
        # Choose the nearest band. Within it, prefer a little extra room to
        # tolerate odometry overshoot; never demand an extra 2cm in a narrow gap.
        options=[]
        for band in bands:
            nearest=min(band,key=lambda r:abs(r[1]))
            padded=[r for r in band if abs(r[1])-abs(nearest[1])<=.04+1e-9 and min(r[2])>=.03+self.GAP_PADDING]
            chosen=min(padded,key=lambda r:abs(r[1])) if padded else nearest
            options.append((abs(nearest[1]),abs(chosen[1]),chosen[1],chosen[2],chosen[3]))
        return sorted(options,key=lambda r:(-r[4],r[0],r[1],-min(r[3])))

    def failed_target_near(self,shift):
        x,y,a=self.pose
        tx=x-shift*math.sin(a); ty=y+shift*math.cos(a)
        return any(math.hypot(tx-p[0],ty-p[1])<.06 for p in self.failed_targets)

    def begin_search_context(self):
        if self.origin is None:
            self.origin=self.pose; self.saved_front=min(self.d['front'],self.FRONT_STOP); self.search_last=self.pose
            self.reset_width_measurement(self.d['front'] < self.clear_threshold())

    def finish_width(self,reason):
        """Latch a measured interval. Never approve a gap from radar alone."""
        span=abs(self.last_clear-self.first_clear) if self.first_clear is not None and self.last_clear is not None else 0.
        window=self.measured_window()
        if window is None:
            self.log(f'GAP REJECTED: sampled clear span {span*100:.1f} cm; need at least {2*(self.HW+self.BORDERLINE_EDGE_GUARD+self.MIN_CENTER_TOL)*100:.1f} cm')
            self.reset_width_measurement(self.d['front']<self.clear_threshold())
            return False
        self.window=window
        self.center_y=sum(window)/2
        guard=(span-(window[1]-window[0]))/2
        if guard<self.EDGE_GUARD-1e-9:
            self.log(f'BORDERLINE GAP CANDIDATE: {span*100:.1f} cm; reduced edge allowance {guard*100:.1f} cm; fresh scan and centering mandatory')
        self.log(f'GAP MEASURED: clear span={span*100:.1f} cm, guarded width={(window[1]-window[0])*100:.1f} cm; {reason}')
        return True

    def choose_gap_or_search(self,points):
        # Forward is an available VFH candidate only outside an active
        # avoidance episode. Measured-gap authorization is separate.
        if self.origin is None and self.scan_reason not in ('FRONT_OBSTACLE','INITIAL_BLOCKED') and self.direction_clear('forward') and self.path_clear('forward',self.PASSAGE_LOOKAHEAD,points,passage=True):
            self.vfh.update(points,horizon=self.PREDICT)
            if self.vfh.choose(['forward'],{'forward':self.d['front']})=='forward':
                self.start_motion('forward','FORWARD',points); return
        self.begin_search_context()
        if self.search_total>=self.MAX_SEARCH:
            self.blocked('Maximum avoidance travel reached'); return
        scores={s:self.usable(s,points) for s in ('left','right')}
        # Candidate mask: full rectangular swept path and live side distance.
        allowed=['strafe_'+side for side in scores if scores[side]>=self.MIN_MOVE]
        if self.side is not None and self.switches>=1:
            allowed=[cmd for cmd in allowed if cmd=='strafe_'+self.side]
        # Predict promising search directions from the existing sweep. These
        # candidates never grant permission to enter a gap.
        options=self.gap_options(points,self.rays(),scores) if self.side is None else []
        bonus={}
        for row in options:
            shift=row[2]
            if abs(shift)>=self.MIN_MOVE:
                cmd='strafe_left' if shift>0 else 'strafe_right'
                bonus[cmd]=max(bonus.get(cmd,0.),max(0.,25-10*abs(shift)))
        committed='strafe_'+self.side if self.side else None
        # Prefer a useful short horizon, then shorten it if both directions
        # would be rejected even though a bounded safe move exists.
        self.vfh.update(points,horizon=.12)
        # Keep commitment to a measured opening while the side remains safe.
        if self.first_clear is not None and committed in allowed:
            allowed=[committed]
        clearance={'strafe_'+side:dist for side,dist in scores.items()}
        cmd=self.vfh.choose(allowed,clearance,committed=committed,gap_bonus=bonus)
        if cmd is None and allowed:
            self.vfh.update(points,horizon=self.PREDICT)
            cmd=self.vfh.choose(allowed,clearance,committed=committed,gap_bonus=bonus)
        self.log('VFH PRIMARY/BINARY: '+self.vfh.summary())
        self.log(f'VFH USABLE TRAVEL: L={scores["left"]*100:.1f} cm, R={scores["right"]*100:.1f} cm')
        if cmd is None:
            self.blocked(f'VFH: no admissible lateral direction; sensors={self.d}, point={self.last_geometry}'); return
        side=DEST[cmd]
        if self.side is not None and side!=self.side:
            if self.switches>=1:
                self.blocked('VFH search direction exhausted'); return
            self.switches+=1
            self.reset_width_measurement(self.d['front']<self.clear_threshold())
        self.side=side; self.travel_target=scores[side]
        self.log(f'VFH SELECT: {cmd}, planned travel {self.travel_target*100:.1f} cm; forward entry locked')
        self.start_motion(cmd,'SEARCH_OPENING',points)

    def track_edge(self,d):
        if self.origin is None or self.side is None or not self.ready() or self.window is not None:
            return
        y=self.lateral_position()
        if d>=self.clear_threshold():
            if not self.seen_wall:
                return  # Need a preceding wall/edge, not an arbitrary clear reading.
            # Bridge only isolated interruptions within the bounded sample spacing;
            # sustained blocked readings terminate the measured interval.
            sign=1 if self.side=='left' else -1
            if (self.last_clear is None or
                abs(y-self.last_clear)>self.MAX_CLEAR_SAMPLE_SPACING or
                sign*(y-self.last_clear)<-.005):
                self.first_clear=y; self.clear_count=0
            self.block_count=0; self.block_start=None; self.last_clear=y; self.clear_count+=1
            if self.clear_count==self.EDGE_CONFIRM:
                self.log('FIRST EDGE: continue sideways; forward entry locked')
            if (self.clear_count>=self.EDGE_CONFIRM and
                abs(y-self.first_clear)>=self.OPEN_ENDED_SPAN):
                if self.finish_width('open-ended measured span'):
                    self.request_scan('MEASURED_GAP_VERIFY')
        else:
            self.seen_wall=True
            if self.first_clear is None: return
            if self.block_count==0: self.block_start=y
            self.block_count+=1
            if self.block_count>=self.EDGE_CONFIRM or abs(y-self.block_start)>.025:
                if self.finish_width('opposite front edge'):
                    self.request_scan('MEASURED_GAP_VERIFY')
                # Rejected narrow openings do not cause a scan or a stop.

    def reject_center(self,reason,points):
        self.stop()
        self.log('MEASURED GAP REJECTED: '+reason)
        if self.center_y is not None and self.origin is not None:
            x,y,a=self.origin
            self.failed_targets.append((x-self.center_y*math.sin(a), y+self.center_y*math.cos(a)))
        self.reset_width_measurement(self.d['front']<self.clear_threshold())
        self.choose_gap_or_search(points)

    def retry_center(self,reason,points):
        self.stop()
        if self.window is None or self.center_retries>=self.MAX_CENTER_RETRIES:
            self.reject_center(reason,points); return
        self.center_retries+=1
        self.log(f'CENTER RECHECK {self.center_retries}/{self.MAX_CENTER_RETRIES}: {reason}; measured gap retained')
        self.request_scan('CENTER_RECHECK')

    def plan_center(self,points):
        if self.window is None or self.center_y is None:
            self.choose_gap_or_search(points); return
        # First try the center of the measured interval. If scan geometry
        # shows an obstacle offset from this center, consider nearby positions
        # inside the SAME measured interval, preserving both 3 cm margins.
        lo,hi=self.window
        current=self.lateral_position()
        mid=(lo+hi)/2
        low=lo+self.HW+self.MIN_CENTER_TOL
        high=hi-self.HW-self.MIN_CENTER_TOL
        targets=[mid]
        if low<=high:
            targets.extend(low+i*.01 for i in range(int((high-low)/.01)+1))
            targets.append(high)
        targets=sorted(set(targets), key=lambda y:abs(y-mid))
        chosen=None
        for target in targets:
            shift=target-current
            shifted=[(x,y-shift) for x,y in points]
            if not self.path_clear('forward',self.PASSAGE_LOOKAHEAD,shifted,passage=True):
                continue
            slack=min(target-lo-self.HW,hi-target-self.HW)
            if abs(shift)<=min(self.CENTER_TOL,max(0.,slack))+1e-9 and lo+self.HW<=current<=hi-self.HW:
                chosen=(target,shift,None); break
            cmd='strafe_left' if shift>0 else 'strafe_right'
            if (abs(shift)+self.ALIGN_STOP_BUFFER<=self.d[DEST[cmd]]-self.ALIGN_SIDE_STOP and
                abs(shift)<=self.search_budget() and self.direction_clear(cmd,alignment=True) and
                self.path_clear(cmd,abs(shift)+self.ALIGN_STOP_BUFFER,points,recovery=True)):
                chosen=(target,shift,cmd); break
        if chosen is None:
            self.retry_center('no safe center/return corridor within measured gap',points); return
        self.center_y,shift,cmd=chosen
        if cmd is None:
            self.enter_measured_gap(points); return
        self.travel_target=abs(shift)
        self.log(f'RETURN TO CENTER: {cmd}, {abs(shift)*100:.1f} cm; one scan')
        self.start_motion(cmd,'ALIGN_OPENING',points)

    def enter_measured_gap(self,points):
        # This is the ONLY forward entry from avoidance. Check the measured
        # interval in the original local odometry frame and the new scan.
        if self.window is None or self.center_y is None:
            self.blocked('No measured gap authorization'); return
        y=self.lateral_position(); lo,hi=self.window
        left=hi-y-.17; right=y-lo-.17
        if (not self.centered_in_window() or
            min(left,right)<.03-1e-9 or
            self.d['front']<=self.FRONT_STOP or
            not self.direction_clear('forward') or
            min(self.d['left'],self.d['right'])<=self.FORWARD_SIDE_STOP or
            not self.path_clear('forward',self.PASSAGE_LOOKAHEAD,points,passage=True)):
            self.retry_center(f'center or scan/live margins insufficient: L={left*100:.1f}, R={right*100:.1f} cm',points)
            return
        self.log(f'GAP VERIFIED AT CENTER: guarded L={left*100:.1f}, R={right*100:.1f} cm; forward')
        self.reset_avoidance()
        self.start_motion('forward','FORWARD',points)

    def try_recovery(self,points):
        close=[s for s in SIDES if self.d[s]<=self.RECOVERY_TRIGGER or (s==self.recovery_side and self.d[s]<self.RECOVERY_TARGET)]
        if not close:
            self.recovery_side=None; self.recovery_attempts=0; return False
        if self.recovery_attempts>=3:
            self.blocked('Recovery attempt limit'); return True
        for side in sorted(close,key=self.d.get):
            cmd=OPPOSITE[side]
            if cmd=='forward': continue  # Never use recovery to enter an unmeasured opening.
            if self.motion_clear(cmd,points,recovery=True):
                self.begin_search_context(); self.reset_width_measurement(self.d['front']<self.clear_threshold()); self.recovery_side=side; self.recovery_attempts+=1
                self.log(f'RECOVERY away from {side}: {self.d[side]*100:.1f} cm')
                self.start_motion(cmd,'RECOVERY',points); return True
        self.blocked(f'No verified recovery direction; point={self.last_geometry}'); return True

    def decide(self):
        self.remember_fixed()
        points=self.points(); self.log(f'SENSORS: {self.d}')
        if self.scan_reason in ('FRONT_OBSTACLE','INITIAL_BLOCKED'):
            self.begin_search_context()
            if self.scan_reason=='FRONT_OBSTACLE': self.seen_wall=True
        if self.window is None and self.try_recovery(points): return
        # A search may end at a lateral travel/safety limit in an open span.
        # Only an already measured, contiguous interval can authorize centering.
        if self.window is None and self.origin is not None and self.measured_window() is not None:
            self.finish_width('side travel limit / scan boundary')
        if self.window is not None:
            self.plan_center(points)
        else:
            self.choose_gap_or_search(points)

    def update_motion(self):
        if self.state=='ALIGN_OPENING' and self.centered_in_window():
            self.enter_measured_gap(self.points()); return
        if not self.direction_clear(self.command):
            if self.state=='ALIGN_OPENING': self.retry_center('alignment directional safety',self.points())
            else: self.request_scan('DIRECTIONAL_SAFETY')
            return
        dx,dy,yaw=local_delta(self.motion_origin,self.pose)
        vx,vy=VECTORS[self.command]; progress=dx*vx+dy*vy; drift=abs(-vy*dx+vx*dy)
        if abs(yaw)>math.radians(2) or drift>.03 or progress<-.01:
            self.blocked('Heading or odometry drift'); return
        if progress>=self.best_progress+.002:
            self.best_progress=progress; self.progress_time=time.monotonic()
            if progress>=.02: self.stall_retries=0
        if time.monotonic()-self.progress_time>2.0:
            if self.stall_retries>=1:
                self.blocked('Repeated motion stall; check Arm.py safety log'); return
            self.stall_retries+=1
            self.request_scan('MOTION_STALLED'); return
        points=self.points()
        if self.state=='RECOVERY':
            if self.d[self.recovery_side]>=self.RECOVERY_TARGET:
                self.recovery_side=None; self.request_scan('RECOVERY_COMPLETE'); return
            if progress>=self.RECOVERY_MAX:
                self.request_scan('RECOVERY_REASSESS'); return
        if self.state in ('SEARCH_OPENING','ALIGN_OPENING'):
            if self.search_total>=self.MAX_SEARCH:
                self.blocked('Maximum search travel reached'); return
            if self.state=='ALIGN_OPENING':
                if self.centered_in_window():
                    self.enter_measured_gap(points); return
                if progress>=self.travel_target:
                    self.retry_center('center overshoot',points); return
            elif progress>=self.travel_target:
                if self.measured_window() is not None:
                    self.finish_width('planned side travel limit')
                    self.request_scan('MEASURED_GAP_VERIFY')
                else:
                    self.request_scan('PLANNED_TRAVEL_COMPLETE')
                return
        remaining=max(0.,self.travel_target-progress) if self.state=='ALIGN_OPENING' else None
        if not self.motion_clear(self.command,points,recovery=self.state in ('RECOVERY','ALIGN_OPENING','SEARCH_OPENING'),distance=remaining):
            self.log(f'PREDICTED BLOCK: {self.last_geometry}')
            if self.state=='ALIGN_OPENING': self.retry_center('alignment predicted path blocked',points)
            else: self.request_scan('PREDICTED_PATH_BLOCKED')
            return
        # No arbitrary 10/15/50 cm stopping targets. For this controlled
        # simulation, new obstacles are detected by the fixed live sensors.
        # Cached hit points do NOT establish that unseen space is free.
        self.motor(self.command)
        now=time.monotonic()
        if now-self.last_log>=1.:
            self.log(f'{self.state}: front={self.d["front"]*100:.1f} cm, L={self.d["left"]*100:.1f}, R={self.d["right"]*100:.1f}, travel={progress*100:.1f} cm')
            self.last_log=now

    def loop(self):
        now=time.monotonic(); elapsed=now-self.state_time
        if self.state=='BLOCKED': self.stop(); return
        if self.state=='WAIT_DATA':
            self.stop()
            if self.ready():
                if self.direction_clear('forward'):
                    self.start_motion('forward','FORWARD',[])
                else: self.request_scan('INITIAL_BLOCKED')
            return
        if self.state=='STOPPING':
            self.stop()
            if elapsed>=.3: self.start_scan()
            return
        if self.state=='RETRY_SCAN':
            self.stop()
            # Wait for the scanner to return home and resume side telemetry.
            if elapsed>=.5 and self.ready() and all(self.times[s]>self.state_time for s in ('left','right')): self.start_scan()
            elif elapsed>12.: self.blocked('Radar failed to return home')
            return
        if self.state=='SCANNING':
            self.stop()
            if self.scan_done and all(s in self.scan_parts and self.scan_parts[s][0]==self.scan_id for s in ('left','right')): self.finish_scan()
            elif elapsed>self.SCAN_TIMEOUT: self.retry_scan('Scan timeout or missing aggregate')
            return
        if self.state=='SETTLING':
            self.stop()
            if elapsed>=.25 and self.ready() and all(self.times[s]>self.state_time for s in SIDES): self.decide()
            elif elapsed>4.: self.blocked('No fresh fixed readings after scan')
            return
        if self.state=='DATA_HOLD':
            self.stop()
            if elapsed>self.DATA_HOLD_TIMEOUT:
                self.blocked('Data hold timed out; stale='+','.join(self.stale_sources())); return
            if self.ready() and elapsed>=.3 and all(self.times[s]>self.state_time for s in SIDES) and self.odom_time>self.state_time:
                if self.hold_pose is None:
                    self.blocked('Cannot validate pose after interruption'); return
                dx,dy,da=local_delta(self.hold_pose,self.pose)
                if math.hypot(dx,dy)>.04 or abs(da)>math.radians(2):
                    self.blocked('Pose discontinuity after data hold; restart required'); return
                # A cached measured window is invalid if pose changed
                # appreciably while telemetry was missing.
                if self.window is not None and math.hypot(dx,dy)>.01:
                    self.reset_width_measurement(self.seen_wall)
                self.log('DATA RECOVERED: stopped; requesting fresh scan')
                self.request_scan('DATA_RECOVERED')
            return
        if not self.ready():
            self.data_hold('Stale sensor or odometry'); return
        if self.moving(): self.update_motion()


def main():
    # Let Python handle Ctrl+C, so the ROS context stays valid for final stop.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node.context.ok():
            try:
                node.stop(); node.scan_pub.publish(String(data='scan_cancel')); time.sleep(.15)
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
