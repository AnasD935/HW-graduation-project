"""Mission topics share the existing single-threaded ROS executor and USB writer."""
import json, time, sqlite3
from autonomous import Mission,config
from controller import geometry
from journal import Journal

class MissionPort:
    def __init__(self,node,String,station,gate,ranges,send):
        self.s,self.g,self.r=station,gate,ranges
        self.m=Mission(station.cycle,lambda line:send([line]))
        self.log=Journal(station.root)
        if self.log.recovery:
            self.m.locked=True
            self.m.phase='Interrupted'
            self.m.reason='Inspect interrupted run #'+str(self.log.recovery['id'])
            self.m.results=self.log.recovery['results']
        self.cfg=None
        self.last=-1
        self.obs=None
        self.checks={}
        self.publish=node.create_publisher(String,'/virabot/mission/state',1)
        self.String=String
        node.create_subscription(String,'/virabot/mission/request',self.command,1)
        node.create_timer(.2,self.report)

    def refresh(self,t):
        s,c,m=self.s,self.s.cycle,self.m
        cfg=obs=None
        camera=False
        try:
            data=config(json.loads(s.approval.with_name('mission.json').read_text()))
            if data['calibration']==json.loads(s.approval.read_text())==json.loads((s.root/'calibration.json').read_text()):
                cfg=data
        except (ValueError,TypeError,OSError,KeyError,AttributeError):pass
        try:
            frame=json.loads((s.runtime/'vision.json').read_text())
            camera=0<=time.time()-frame['time']<.65 and (not cfg or frame['home']==cfg['home'])
            a=frame['marker']
            if camera and cfg and a:
                obs=dict(id=a['id'],stable=a['count']>=4,**geometry(a,cfg['calibration']))
        except (OSError,ValueError,TypeError,KeyError,OverflowError):camera=False
        self.cfg,self.obs=cfg,obs
        cal=cfg['calibration'] if cfg else {}
        self.checks={
            'Approved geometry':bool(cfg and (not m.active or cfg==m.cfg)),
            'Camera':camera,'Mega USB':t-self.g.seen<2 and t-c.cap<2 and t-c.last<2,
            'Four ranges':t-self.r[0]<.75 and all(0<n<=500 for n in self.r[1]),
            'Arm enabled':c.arm,'Pump enabled':c.pump and self.g.pump,
            'Battery':bool(c.volts and c.volts>=cal.get('batteryMin',30)),
            'Tank':bool(c.level and c.level>cal.get('tankMin',100)),
            'Station':not c.fault and (m.active or (not c.active and not self.g.motion)),
            'Emergency latch':not m.locked}
        if not m.active:
            self.checks['Watering cooldown']=not c.db.execute("""
                SELECT 1 FROM watering_logs w JOIN pot_identity i ON w.aruco_id=i.aruco_id
                JOIN watering_profiles p ON p.plant_id=i.plant_id WHERE w.aruco_id IN (1,2,3)
                AND (w.outcome IN ('stopped','failed') OR w.water_delivered_ml>0)
                AND julianday(w.logged_at_utc)>=julianday('now')-max(3600,p.recheck_delay_s)/86400.0 LIMIT 1
            """).fetchone()
            self.checks['Three profiles']=all(c.db.execute(
                "SELECT count(*) FROM pot_identity i JOIN watering_profiles p ON i.plant_id=p.plant_id WHERE i.aruco_id=?",
                (i,)).fetchone()[0]==1 for i in (1,2,3))

    def checkpoint(self):
        try:
            self.log.save(self.m,self.r[1])
        except (sqlite3.Error,ValueError):
            self.m.stop('Mission log unavailable')

    def command(self,msg):
        try:
            req=json.loads(msg.data)
            if not isinstance(req,dict):return
            now=time.monotonic()
            if req.get('op')=='start':
                self.refresh(now)
                self.s.cycle.aligned=self.s.aligned
            self.m.request(req,now,self.checks,self.cfg)
            self.checkpoint()
            if self.m.locked:self.g.motion=None
        except (ValueError,TypeError,KeyError,sqlite3.Error):
            if self.m.active:self.m.stop('Invalid request')

    def tick(self,t):
        if not self.m.active:return
        try:
            if t-self.last>=.08:
                self.refresh(t)
                self.last=t
            self.m.tick(t,self.checks,self.r[1],self.obs)
            self.checkpoint()
        except (ValueError,TypeError,KeyError,sqlite3.Error) as e:
            self.m.stop(str(e)[:90])

    def report(self):
        if not self.m.active:self.refresh(time.monotonic())
        state=self.m.state(self.checks)
        self.checkpoint()
        state.update(history=[] if self.m.active else self.log.history(),ranges=self.r[1],marker=self.obs)
        self.publish.publish(self.String(data=json.dumps(state,allow_nan=False)))
