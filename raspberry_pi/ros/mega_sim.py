"""Timed MegaPi serial emulator. Same protocol as the real station, no hardware imports."""
import json
import sqlite3
from pathlib import Path
try:
    from .controller import Cycle,DEFAULT,validate,geometry
except ImportError:
    from controller import Cycle,DEFAULT,validate,geometry

class Mega:
    def __init__(self,mode="Dry",raw=700):
        self.mode=mode
        self.raw=raw
        self.due=None
        self.time=0
        self.position=0
        self.water=0 if mode=="Empty tank" else 80
        self.last=0
        self.trace=[]
        self.op=None
        self.error=False

    def send(self,line):
        self.trace.append(line)
        if line=="X":
            self.due=self.op=None
            return
        if line=="S":
            self.last=self.time
            return
        prefix,seq,op,n=line.split()
        n=int(n)
        if prefix!="VC" or self.due is not None or op not in ("PULSE","DOWN","UP","READ"):
            self.error=True
            return
        self.op=op
        self.seq=seq
        self.amount=n
        self.last=self.time
        duration=n/1000 if op=="PULSE" else .04 if op=="READ" else (2*n/50)**.5
        self.due=self.time+duration

    def tick(self,t):
        self.time=t
        if self.mode=="USB loss" and t>=1:
            if t-self.last>.55:
                self.op=self.due=None
            return []
        lines=[f"ADC {self.raw}","CAP2 1 1",f"TELEM WATER {self.water} BATTERY_V 12.2"]
        if self.error or (self.op and t-self.last>.55):
            self.op=self.due=None
            return lines+["FAULT TIMEOUT"]
        if self.due is not None and t>=self.due:
            op,n=self.op,self.amount
            self.op=self.due=None
            if (op=="DOWN" and self.mode=="Limit") or (op=="PULSE" and self.mode=="Pump fault"):
                return lines+["ERR"]
            if op=="READ":
                n=1023 if self.mode=="Probe fault" else self.raw
            if op=="UP": self.position-=n
            if op=="DOWN": self.position+=n
            if self.mode!="Lost ACK":
                lines.append(f"DONE {self.seq} {n}")
        return lines

def fixture():
    db=sqlite3.connect(":memory:")
    db.executescript(Path(__file__).with_name("schema.sql").read_text(encoding="utf8"))
    db.executescript("""
        INSERT INTO plants VALUES(1,'Bench specimen','TEST');
        INSERT INTO pot_identity(aruco_id,plant_id,score) VALUES(1,1,1);
        INSERT INTO watering_profiles VALUES(1,1,'fixture',NULL,NULL,45,55,65,10,20,15,'simulation',NULL);
    """)
    return db

MODES=("Dry","Wet","Empty tank","USB loss","Limit","Pump fault","Probe fault","Lost ACK","Browser loss")
def simulate(mode,c=DEFAULT):
    if mode not in MODES:
        raise ValueError("Unknown scenario")
    c=validate(c)
    raw=round(c["dry"]+(c["wet"]-c["dry"])*(.7 if mode=="Wet" else .2))
    mega=Mega(mode,raw)
    db=fixture()
    cycle=Cycle(db,mega.send)
    try:
        for line in mega.tick(0):
            cycle.receive(line,0)
        try:
            cycle.start(1,c,0)
        except ValueError as e:
            cycle.stop(str(e))
        for i in range(1,1001):
            t=i*.05
            if mode!="Browser loss":
                cycle.keep=t
            for line in mega.tick(t):
                cycle.receive(line,t)
            cycle.tick(t)
            if not cycle.active:
                break
        return dict(cycle.state(),seconds=round(t,2),position=mega.position,
                    wire=[x for x in mega.trace if x!="S"],
                    readings=db.execute("select count(*) from sensor_readings").fetchone()[0],
                    logs=[dict(x) for x in db.execute("select outcome,reason from watering_logs")])
    finally:
        db.close()

if __name__=="__main__":
    for mode in MODES:
        r=simulate(mode)
        print(mode,r["phase"],r["note"],r["estimated_ml"])
