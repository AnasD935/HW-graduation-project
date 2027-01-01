"""Webots-only adapter: kinematic base, rendered ArUco frames, simulated Mega and SQLite."""
from controller import Supervisor
import json,sys,os,traceback,math
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root.parent))
out=Path(os.getenv('VIRABOT_OUT',root/'results'))
out.mkdir(exist_ok=True)
r=Supervisor()
mode=os.getenv("VIRABOT_CASE","normal")
report=dict(case=mode,engine="Webots R2025a",status="Running",events=[],trace=[],pots=[],obstacles=[],results=[],minimum_gap=99)
def save():
    tmp=out/'report.tmp'
    tmp.write_text(json.dumps(report,ensure_ascii=False),encoding='utf8')
    # On Windows a simultaneous dashboard read may briefly deny a rename.
    import time
    for attempt in range(30):
        try:
            tmp.replace(out/'report.json')
            return
        except PermissionError:
            if attempt==29:raise
            time.sleep(.01)

class World:
    def __init__(self):
        self.pos=r.getSelf().getField('translation')
        self.rot=r.getSelf().getField('rotation')
        self.slide=r.getFromDef('CARRIAGE').getField('translation')
        self.cam=r.getDevice('Plant camera')
        self.crates=[r.getFromDef("CRATE"+str(i)).getField('translation') for i in range(4)]
        self.pots={}
        self.soil={}
        self.tag=0
        self.phase="Start"
        self.heading=0.
        self.z=.51
        self.xy=HOME
        self.count=0
        self.db=fixture()
        self.db.executemany("INSERT INTO pot_identity(aruco_id,plant_id,score) VALUES(?,1,1)",[(2,),(3,)])
        self.db.commit()
        self.extra=False
        if mode=="blocked":self.crates[3].setSFVec3f([0,1.1,.15])
        if mode=="missing":r.getFromDef('LABEL1').getField('translation').setSFVec3f([0,0,-3])
        for i in (1,2,3):
            f=r.getFromDef('POT'+str(i)).getField('translation')
            x,y,h=f.getSFVec3f()
            if mode=="heights":
                h=[.44,.205,.365][i-1]
                f.setSFVec3f([x,y,h])
            self.pots[i]=(x,y)
            self.soil[i]=h
            report["pots"].append([i,x,y,h])
        self.step()

    def boxes(self):
        obs=[f.getSFVec3f()[:2] for f in self.crates]
        report["obstacles"]=[pt for pt in obs if pt[0]<2.3]
        return [(x,y,.15,.15) for x,y in obs]+[(x,y,.126,.126) for x,y in self.pots.values()]

    def mark(self,phase,**data):
        self.phase=phase
        report['events'].append(dict(t=round(r.getTime(),2),phase=phase,tag=self.tag,**data))
        save()

    def step(self):
        self.count+=1
        if self.count>18000:raise RuntimeError("Time budget")
        if self.count%8==0 and (out/'stop').exists():raise RuntimeError('Stopped by operator')
        self.pos.setSFVec3f([*self.xy,0])
        self.rot.setSFRotation([0,0,1,self.heading])
        self.slide.setSFVec3f([0,0,self.z])
        if r.step(32)==-1:raise RuntimeError("Webots shutdown")
        actual=r.getSelf().getPosition()[:2]
        if math.dist(actual,self.xy)>.002:raise RuntimeError('Pose mismatch')
        clearance=gap(actual,self.boxes())
        report["minimum_gap"]=min(report["minimum_gap"],round(clearance,4))
        if clearance<=0:raise RuntimeError("Clearance violation")
        if self.count%8==0 or self.phase=="Complete":
            report["trace"].append([round(r.getTime(),2),round(actual[0],3),round(actual[1],3),round(self.z,4),self.tag,self.phase,round(self.heading,3)])
        if self.count%100==0:save()

    def drive(self,dest,name):
        if self.z<.50:raise RuntimeError("Probe not parked")
        if self.phase!=name:self.mark(name)
        while math.dist(self.xy,dest)>.00001:
            if mode=="dynamic" and not self.extra and self.xy[1]>-.95:
                self.extra=True
                self.crates[3].setSFVec3f([-.55,-.35,.15])
                self.step()
                self.mark("New obstacle")
                return False
            if not segment(self.xy,dest,self.boxes()):return False
            ratio=min(1,.008/math.dist(self.xy,dest))
            self.xy=tuple(x+ratio*(y-x) for x,y in zip(self.xy,dest))
            self.step()
        return True

    def face(self,forward):
        self.mark('Turn')
        self.fwd=forward
        while True:
            d=math.remainder(math.atan2(-forward[0],forward[1])-self.heading,2*math.pi)
            if abs(d)<.0001:return
            self.heading+=max(-.037,min(.037,d))
            self.step()

    def height(self,target):
        if not .07<=target<=.515:raise RuntimeError("Arm limits")
        while abs(self.z-target)>.00001:
            self.z+=max(-.002,min(.002,target-self.z))
            self.step()

    def scan(self,tag):
        self.mark('Search')
        self.cam.enable(32)
        try:
            for height in (.36,.27,.18,.09):
                self.height(height)
                matches=[]
                for i in range(5):
                    self.step()
                    image=np.frombuffer(self.cam.getImage(),np.uint8).reshape(360,480,4)[:,:,:3].copy()
                    obs=observation(image,tag)
                    if not obs:continue
                    matches.append(estimate(obs['u'],obs['v'],obs['width'],self.z,240/math.tan(self.cam.getFov()/2)))
                if len(matches)>=3:
                    side,h,depth=np.median(matches,axis=0).tolist()
                    cv2.imwrite(str(out/f'pot-{tag}.jpg'),image)
                    self.mark("ArUco",height=round(h,4),range=round(depth,4),offset=round(side,4))
                    return side,h,depth
            cv2.imwrite(str(out/'unidentified.jpg'),image)
            raise RuntimeError(f"Marker {tag} not found")
        finally:self.cam.disable()

    def verify(self,tag,soil):
        tip=offset(self.xy,self.fwd,.36,.02)
        if math.dist(tip,self.pots[tag])>.099 or abs(self.soil[tag]-soil)>.009:
            raise RuntimeError("Probe outside soil envelope")
        self.mark("Aligned",error_mm=round(1000*abs(soil-self.soil[tag]),1))

    def service(self,tag,soil):
        mega=Mega("Pump fault" if mode=="pump" else "Dry",raw={1:700,2:450,3:630}[tag])
        cycle=Cycle(self.db,mega.send)
        t=r.getTime()
        for line in mega.tick(t):cycle.receive(line,t)
        cycle.start(tag,dict(DEFAULT,stroke=25,steps=40),t)
        anchor=self.z
        while cycle.active:
            t=r.getTime()
            cycle.keep=t
            for line in mega.tick(t):cycle.receive(line,t)
            cycle.tick(t)
            if self.phase!=cycle.phase:self.mark(cycle.phase)
            steps=mega.position
            if mega.op in ('DOWN','UP'):
                # Stepper acceleration model used by the bench Mega.
                elapsed=max(0,(2*mega.amount/50)**.5-(mega.due-t))
                steps+=min(mega.amount,25*elapsed**2)*(1 if mega.op=='DOWN' else -1)
            self.z=anchor-steps/40000
            if mega.op in ('READ','PULSE') and not .004<self.soil[tag]-self.z<.026:
                cycle.stop('Depth check')
            self.step()
        if cycle.fault or mega.position!=0:raise RuntimeError(cycle.note or 'Probe not returned')
        row=self.db.execute("SELECT outcome,water_delivered_ml FROM watering_logs WHERE aruco_id=?",(tag,)).fetchone()
        report['results'].append(dict(id=tag,soil_mm=round(soil*1000),moisture=cycle.pct,ml=row[1],outcome=row[0]))
        self.mark("Serviced")

try:
    import cv2,numpy as np
    from ros.navigation import Navigator,HOME,segment,gap,offset,estimate
    from ros.controller import Cycle,DEFAULT
    from ros.mega_sim import Mega,fixture
    from vision_observation import observation
    world=World()
    nav=Navigator(world)
    nav.run()
    world.step()
    report['status']='Complete'
except Exception as exc:
    report.update(status="Stopped",reason=str(exc))
    (out/'last-error.txt').write_text(traceback.format_exc())
finally:
    report['seconds']=round(r.getTime(),2)
    report['total_ml']=sum(row['ml'] for row in report['results'])
    save()
    r.simulationQuit(0)


