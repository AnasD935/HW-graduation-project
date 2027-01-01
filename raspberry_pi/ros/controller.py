"""One supervised pot cycle. Tick from a ROS executor or a deterministic bench clock."""
import math
import secrets
import sqlite3
from statistics import median

DEFAULT = dict(dry=800, wet=300, flow=10, stop=25, stroke=12, steps=80,
               tagSize=50, fx=600, offset=30, reach=110, tankMin=15, batteryMin=10)
LIMITS = dict(dry=(1,1022),wet=(1,1022),flow=(0.1,200),stop=(20,120),
              stroke=(0,30),steps=(1,2000),tagSize=(10,150),fx=(50,5000),
              offset=(-300,300),reach=(30,600),tankMin=(10,90),batteryMin=(1,28))

def validate(c):
    if not isinstance(c,dict) or c.keys()!=DEFAULT.keys():
        raise ValueError("Missing or unknown calibration fields")
    for k,(lo,hi) in LIMITS.items():
        if type(c[k]) not in (float,int) or not lo<=c[k]<=hi:
            raise ValueError("Invalid "+k)
    if abs(c["dry"]-c["wet"])<50 or int(c["dry"])!=c["dry"] or int(c["wet"])!=c["wet"]:
        raise ValueError("Use distinct integer ADC endpoints at least 50 counts apart")
    if c["steps"]*c["stroke"]>3500:
        raise ValueError("Stroke exceeds firmware step budget")
    return dict(c)

def moisture(raw,c):
    if not 1<=raw<=1022:
        raise ValueError("Probe out of range")
    return round(min(100,max(0,100*(raw-c["dry"])/(c["wet"]-c["dry"]))),1)

def geometry(obs,c):
    if obs["width"]<12 or not all(math.isfinite(obs[k]) for k in ("width","u","cx")):
        raise ValueError("Invalid marker")
    return dict(range_mm=round(c["fx"]*c["tagSize"]/obs["width"],1),
                shift_mm=round((obs["u"]-obs["cx"])*c["tagSize"]/obs["width"]-c["offset"],1))

class Cycle:
    def __init__(self,db,send):
        self.db=db
        db.row_factory=sqlite3.Row
        db.execute("PRAGMA foreign_keys=ON")
        self.send=send
        self.active=False
        self.phase="Idle"
        self.note=""
        self.tag=None
        self.pct=None
        self.adc=None
        self.raw=None
        self.ml=0
        self.events=[]
        self.seq=secrets.randbelow(900000)+1000
        self.last=-100
        self.cap=-100
        self.level=self.volts=None
        self.pump=self.arm=False
        self.fault=False
        self.pending=None
        self.log_id=None

    def state(self):
        return dict(active=self.active,phase=self.phase,note=self.note,tag=self.tag,
                    moisture=self.pct,adc=self.adc,raw=self.raw,estimated_ml=round(self.ml,2),
                    water=self.level,voltage=self.volts,events=self.events[-18:],fault=self.fault)

    def event(self,msg):
        self.events.append(msg)
        self.events=self.events[-40:]

    def check(self,t):
        if t-self.last>2.4 or t-self.cap>2.4:
            raise ValueError("Telemetry expired")
        if self.volts is None or self.volts<self.c["batteryMin"]:
            raise ValueError("Battery unavailable or low")

    def start(self,tag,config,t,water=True):
        if self.active or self.fault:
            raise ValueError("Busy or stopped")
        self.c=validate(config)
        self.check(t)
        if type(tag)!=int or not 0<=tag<=49:
            raise ValueError("Bad tag")
        row=self.db.execute("SELECT plant_id FROM pot_identity WHERE aruco_id=?",(tag,)).fetchone()
        if not row:
            raise ValueError("Pot not registered")
        self.plant=row[0]
        rows=self.db.execute("SELECT * FROM watering_profiles WHERE plant_id=?",(self.plant,)).fetchall()
        self.profile=rows[0] if len(rows)==1 else None
        self.irrigate=water
        if water:
            if not self.profile or not self.pump:
                raise ValueError("One approved profile and pump required")
            p=self.profile
            if self.db.execute("""SELECT 1 FROM watering_logs WHERE aruco_id=? AND
                 (outcome IN ('stopped','failed') OR water_delivered_ml>0)
                 AND julianday(logged_at_utc)>=julianday('now')-?/86400.0 LIMIT 1""",
                 (tag,max(p["recheck_delay_s"],3600))).fetchone():
                raise ValueError("Repeat watering lockout")
            if self.level is None or self.level<=self.c["tankMin"]:
                raise ValueError("Tank low or unknown")
        self.travel=round(self.c["stroke"]*self.c["steps"])
        if self.travel and not self.arm:
            raise ValueError("Automatic stroke disabled on Mega")
        self.tag=tag
        self.events=[]
        self.note=""
        self.ml=0
        self.pct=self.raw=self.log_id=None
        self.lowered=False; self.samples=[]
        self.active=True
        self.since=t
        self.keep=t
        self.ping=t
        self.pending=None
        self.phase="Settle"
        self.send("X")
        self.event("Stationary check")
        self.deadline=t+.6

    def issue(self,op,n,t):
        self.seq+=1
        self.pending=op
        self.arg=n
        self.deadline=t+(15 if op in ("DOWN","UP") else 1.5)
        self.phase=op
        self.send(f"VC {self.seq} {op} {n}")
        self.event(f"{op} {n}")

    def log(self,outcome,reason):
        pid=self.profile["id"] if self.profile else None
        with self.db:
            if self.log_id is None:
                self.log_id=self.db.execute("""INSERT INTO watering_logs
                (aruco_id,plant_id,profile_id,moisture_before_pct,water_delivered_ml,outcome,reason)
                VALUES(?,?,?,?,?,?,?)""",(self.tag,self.plant,pid,self.pct,self.ml,outcome,reason)).lastrowid
            else:
                self.db.execute("""UPDATE watering_logs SET outcome=?,reason=?,water_delivered_ml=?,
                    logged_at_utc=CURRENT_TIMESTAMP WHERE id=?""",(outcome,reason,self.ml,self.log_id))

    def stop(self,reason):
        was=self.active
        self.active=False
        self.fault=True
        self.phase="Stopped"
        self.note=reason
        self.event(reason)
        self.send("X")
        if was:
            self.log("stopped",reason+"; check probe and actual water before restart")

    def finish(self):
        self.send("X")
        self.phase="Complete"
        self.active=False
        self.event("Station complete")
        self.note="Estimated volume from timed pulses" if self.ml else self.note

    def retract(self,t):
        if self.travel:
            self.issue("UP",self.travel,t)
        else:
            self.finish()

    def pulse(self,t):
        if self.level is None or self.level<=self.c["tankMin"] or not self.pump:
            return self.stop("Tank or pump unavailable")
        self.issue("PULSE",(self.left if self.left<=500 else min(500,self.left-50)),t)

    def receive(self,line,t):
        fields=line.split()
        try:
            if fields[:1]==["ADC"] and len(fields)==2:
                n=int(fields[1])
                self.adc=n if 0<=n<=1023 else None
            elif fields[:1]==["CAP2"] and len(fields)==3:
                self.arm,self.pump=fields[1]=="1",fields[2]=="1"
                self.cap=t
            elif line.startswith("TELEM WATER "):
                self.last=t
                self.level=self.volts=None
                if len(fields)==5 and fields[3]=="BATTERY_V":
                    if fields[2]!="NA" and 0<=float(fields[2])<=100:
                        self.level=float(fields[2])
                    if 0<float(fields[4])<=30:
                        self.volts=float(fields[4])
            elif self.active and (line=="ERR" or line.startswith(("EMERGENCY","FORWARD STOP","FAULT"))):
                return self.stop("Mega rejected command")
            elif self.active and self.pending and fields[:2]==["DONE",str(self.seq)]:
                self.check(t)
                if t>self.deadline or t-self.keep>1:
                    return self.stop("Late acknowledgement")
                op=self.pending
                self.pending=None
                n=int(fields[2])
                if op!="READ" and n!=self.arg:
                    return self.stop("Unexpected acknowledgement")
                if op=="DOWN":
                    self.phase="Settle"
                    self.deadline=t+1.9
                    self.lowered=True
                elif op=="UP":
                    self.finish()
                elif op=="READ":
                    moisture(n,self.c)
                    self.samples.append(n)
                    if len(self.samples)<3:
                        self.phase="Sample"
                        self.deadline=t+.15
                        return
                    if max(self.samples)-min(self.samples)>60:
                        return self.stop("Unstable soil signal")
                    self.raw=int(median(self.samples))
                    self.pct=moisture(self.raw,self.c)
                    with self.db:
                        self.db.execute("""INSERT INTO sensor_readings
                        (aruco_id,plant_id,raw_adc,moisture_pct) VALUES(?,?,?,?)""",
                        (self.tag,self.plant,self.raw,self.pct))
                    self.event(f"Moisture {self.pct}%")
                    if not self.irrigate or self.pct>=self.profile["start_below_pct"]:
                        self.note="Measurement only" if not self.irrigate else "Sufficient moisture"
                        if self.irrigate:
                            self.log("skipped",self.note)
                        return self.retract(t)
                    self.left=math.floor(1000*min(self.profile["dose_ml"],self.profile["max_cycle_ml"])/self.c["flow"])
                    if not 50<=self.left<=5000:
                        return self.stop("Dose outside 50–5000 ms budget")
                    self.log("stopped","Unconfirmed dose; inspect before retry")
                    self.pulse(t)
                elif op=="PULSE":
                    self.left-=n
                    self.ml+=n*self.c["flow"]/1000
                    if self.left:
                        self.log("stopped","Partial timed dose")
                        self.phase="Rest"
                        self.deadline=t+.7
                    else:
                        self.log("completed","Estimated from acknowledged pulse time, no flow meter")
                        self.retract(t)
        except (ValueError,IndexError,OverflowError,sqlite3.Error):
            if self.active:
                self.stop("Invalid data or storage error")

    def tick(self,t):
        if not self.active:
            return
        try:
            self.check(t)
        except ValueError as e:
            return self.stop(str(e))
        if t-self.keep>1 or t-self.since>65:
            return self.stop("Operator heartbeat or cycle timeout")
        if t-self.ping>=.15:
            self.send("S")
            self.ping=t
        if t<self.deadline:
            return
        if self.pending:
            return self.stop("Mega acknowledgement timeout")
        if self.phase=="Settle" and not self.lowered and hasattr(self,"aligned") and not self.aligned():
            return self.stop("Alignment changed before probe entry")
        if self.phase=="Rest":
            self.pulse(t)
        elif self.phase=="Settle" and self.travel and not getattr(self,"lowered",False):
            self.issue("DOWN",self.travel,t)
        else:
            self.issue("READ",0,t)
