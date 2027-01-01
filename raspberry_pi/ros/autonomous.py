"""Feedback-driven mission. Shared by the ROS USB owner and the isolated bench."""
import json, math, secrets
try:
    from .controller import validate
except ImportError:
    from controller import validate

def config(data):
    c=validate(data['calibration'])
    home=data['home']
    drops=data['dropSteps']
    if (data.get('commissioned') is not True or type(home)!=int or home not in range(4,50)
        or not isinstance(drops,list) or len(drops)!=3 or round(c['stroke']*c['steps'])<1
        or any(type(n)!=int or not 0<=n<=50000 for n in drops)
        or type(data['homeRange'])!=int or not 100<=data['homeRange']<=1500):
        raise ValueError("Invalid mission calibration")
    return data

class Mission:
    def __init__(self,cycle,send):
        self.cycle,self.send=cycle,send
        self.active=self.locked=False
        self.phase='Idle'
        self.reason=''
        self.nonce=secrets.token_hex(12)
        self.owner=None
        self.results=[]
        self.target=None
        self.motion=None
        self.pending=None
        self.events=[]

    def state(self,checks):
        return dict(active=self.active,locked=self.locked,phase=self.phase,reason=self.reason,
                    nonce=self.nonce,owner=self.owner,target=self.target,results=self.results,
                    checks=checks,events=self.events[-24:],motion=self.motion,cycle=self.cycle.state())

    def change(self,phase,t):
        self.phase=phase
        self.since=t
        self.events.append(dict(phase=phase,tag=self.target,t=round(t-self.start,2)))

    def stop(self,reason):
        self.send('X')
        self.motion=None
        self.active=False
        self.locked=True
        self.phase='Stopped'
        self.reason=reason
        self.pending=None
        self.nonce=secrets.token_hex(12)
        if self.cycle.active:self.cycle.stop(reason)

    def request(self,msg,t,checks,cfg):
        if not isinstance(msg,dict):return
        op=msg.get('op')
        if op=='stop':return self.stop('Emergency stop')
        owner=msg.get('owner')
        if not isinstance(owner,str) or not 1<=len(owner)<=64 or msg.get('nonce')!=self.nonce:return
        if op=='keep' and self.active and self.owner==owner:self.keep=t
        if op!='start' or self.active or self.locked or msg.get('confirmed') is not True:return
        if not checks or not all(checks.values()) or not cfg:
            self.reason='Preflight failed'
            return
        self.cfg=config(cfg)
        self.order=[2,1,3,cfg['home']]
        self.target=self.order[0]
        self.start=self.keep=self.next_move=t
        self.drop=self.retries=0
        self.owner=owner
        self.nonce=secrets.token_hex(12)
        self.results,self.events=[],[]
        self.active=True
        self.reason=''
        self.send('X')
        self.change('Search',t)

    def receive(self,line,t):
        if not self.active:return
        if line.startswith(('ERR','FAULT','EMERGENCY','FORWARD STOP','FORWARD BLOCKED')):return self.stop(line[:64])
        if self.pending and line.startswith('DONE '):
            seq,n,sign,deadline=self.pending
            if line!=f'DONE {seq} {n}' or t>deadline:return self.stop('Invalid arm acknowledgement')
            self.drop+=sign*n
            self.pending=None

    def lift(self,dest,t):
        if self.pending:
            if t>self.pending[3]:self.stop('Arm timeout')
            else:self.send('S')
            return False
        if self.drop==dest:return True
        n=min(3000,abs(dest-self.drop))
        sign=1 if dest>self.drop else -1
        op='DOWN' if sign>0 else 'UP'
        self.cycle.seq+=1
        self.pending=(self.cycle.seq,n,sign,t+15)
        self.send(f'VC {self.cycle.seq} {op} {n}')
        return False

    def pulse(self,name,t):
        self.motion=name
        self.send('W '+name)
        self.brake=t+.095
        self.next_move=t+.55

    def tick(self,t,checks,ranges,obs):
        if not self.active:return
        c=self.cycle
        if t-self.keep>.85:return self.stop('Dashboard heartbeat lost')
        bad=next((k for k,v in checks.items() if not v),None)
        if bad or c.fault:return self.stop(c.note if c.fault else bad)
        if t-self.start>900 or t-self.since>180:return self.stop('Mission timeout')
        cal=self.cfg['calibration']
        limit=cal['stop']
        if self.motion:
            side={'forward':0,'strafe_left':1,'strafe_right':2,'backward':3}.get(self.motion)
            if t>=self.brake or (min(ranges) if side is None else ranges[side])<=limit:
                self.send('X')
                self.motion=None
            return
        if t<self.next_move:return
        home=self.target==self.cfg['home']
        seen=obs and obs['id']==self.target
        if self.phase=='Search':
            if t-self.since>45:return self.stop('Marker missing')
            if not seen:
                if min(ranges)<=limit:return self.stop('No turning clearance')
                return self.pulse('left' if self.target==1 else 'right',t)
            if not obs['stable']:return
            self.change('Align',t)
        if self.phase=='Align':
            if not seen:return self.stop('Target lost')
            if not obs['stable']:return
            shift=obs['shift_mm']
            err=obs['range_mm']-(self.cfg['homeRange'] if home else cal['reach'])
            if not all(map(math.isfinite,(shift,err))):return self.stop('Bad observation')
            if abs(shift)<=5 and abs(err)<=8:
                self.send('X')
                if home:
                    self.active=False
                    self.change('Complete',t)
                    return
                self.change('Lower',t)
                return
            if abs(shift)>5:
                side=2 if shift>0 else 1
                if ranges[side]<=limit:return self.stop('Side blocked')
                return self.pulse('strafe_right' if side==2 else 'strafe_left',t)
            if err<0:
                if ranges[3]<=limit:return self.stop('Rear blocked')
                return self.pulse('backward',t)
            if ranges[0]<=limit:
                if self.retries>=3 or max(ranges[1:3])<=limit+10:return self.stop('Route blocked')
                self.retries+=1
                self.change('Avoid',t)
                return self.pulse('strafe_left' if ranges[1]>ranges[2] else 'strafe_right',t)
            return self.pulse('forward',t)
        if self.phase=='Avoid':
            if ranges[0]>limit and seen:
                self.change('Align',t)
                return self.pulse('forward',t)
            self.change('Search',t)
            return
        if self.phase=='Lower':
            if not self.lift(self.cfg['dropSteps'][self.target-1],t):return
            self.change('Verify',t)
            return
        if self.phase=='Verify':
            if t-self.since>4:return self.stop('Dock verification failed')
            if t-self.since<.8 or not seen or not obs['stable']:return
            if abs(obs['shift_mm'])>5 or abs(obs['range_mm']-cal['reach'])>8:return self.stop('Dock drift')
            if any(r['id']==self.target for r in self.results):return self.stop('Duplicate pot')
            c.start(self.target,cal,t)
            self.change('Irrigate',t)
        elif self.phase=='Irrigate':
            c.keep=t
            if c.active:return
            if c.phase!='Complete':return self.stop('Cycle incomplete')
            self.results.append(dict(id=self.target,moisture=c.pct,ml=round(c.ml,2)))
            self.change('Raise',t)
        elif self.phase=='Raise':
            if not self.lift(0,t):return
            self.change('Retreat',t)
        elif self.phase=='Retreat':
            if not seen or t-self.since>15:return self.stop('Retreat unverified')
            if obs['range_mm']<cal['reach']+180:
                if ranges[3]<=limit:return self.stop('Rear blocked')
                return self.pulse('backward',t)
            self.retries=0
            self.target=self.order[len(self.results)]
            self.change('Search',t)
