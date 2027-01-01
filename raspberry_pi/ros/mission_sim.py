"""Deterministic camera/range feedback and Mega emulator. No ROS, USB or persistent DB."""
try:
    from .autonomous import Mission
    from .mega_sim import fixture,Mega
    from .controller import Cycle,DEFAULT,geometry
except ImportError:
    from autonomous import Mission
    from mega_sim import fixture,Mega
    from controller import Cycle,DEFAULT,geometry

CASES=('Normal','Detour','Blocked','Missing tag','Camera loss','Heartbeat loss','Pump fault',
       'USB loss','Empty tank','Limit','Stop','Lost ACK','Rear blocked','Dock drift','Probe fault')

def run(case):
    if case not in CASES:raise ValueError('Unknown scenario')
    db=fixture()
    try:
        db.executemany('INSERT INTO pot_identity(aruco_id,plant_id,score) VALUES(?,1,1)',[(2,),(3,)])
        db.commit()
        mega=Mega(case)
        cfg=dict(commissioned=True,calibration=dict(DEFAULT,steps=10,reach=320),
                 home=4,homeRange=480,dropSteps=[360,220,60])
        cal=cfg['calibration']
        env=dict(distance=500,shift=20,found=None,obstacle=case in ('Blocked','Detour'))
        wheel=[]
        def send(line):
            if not line.startswith('W '):return mega.send(line)
            if mega.position or mega.op:raise AssertionError('Motion with arm down')
            cmd=line[2:]
            wheel.append(cmd)
            if cmd in ('left','right'):
                env.update(distance=500,shift=20,found=m.target)
            elif cmd=='forward':env['distance']-=20
            elif cmd=='backward':env['distance']+=20
            else:
                env['shift']+=10 if cmd=='strafe_left' else -10
                if case=='Detour' and m.phase=='Avoid':env['obstacle']=False
        c=Cycle(db,send)
        m=Mission(c,send)
        checks={'Camera':True,'USB':True,'Tank':case!='Empty tank'}
        def command(op):
            m.request(dict(op=op,nonce=m.nonce,owner='bench',confirmed=True),t,checks,cfg)
        for i in range(20001):
            t=i*.05
            mega.raw={1:700,2:450,3:630}.get(m.target,450)
            for line in mega.tick(t):
                m.receive(line,t)
                c.receive(line,t)
            if not i:command('start')
            if not m.active:break
            if case!='Heartbeat loss' or t<2:command('keep')
            if case=='Stop' and c.phase=='DOWN':command('stop')
            if case=='Camera loss' and t>2:checks['Camera']=False
            checks['USB']=t-c.cap<2
            obs=None
            if env['found']==m.target and case!='Missing tag':
                shift=env['shift']+(12 if case=='Dock drift' and m.phase=='Verify' else 0)
                scale=env['distance']/cal['fx']
                a=dict(width=cal['tagSize']/scale,cx=640,u=640+(shift+cal['offset'])/scale)
                obs=dict(id=m.target,stable=True,**geometry(a,cal))
            blocked=env['obstacle'] and not env['shift']
            side=12 if blocked and case=='Blocked' else 120
            ranges=[15 if blocked else 100,side,side,12 if case=='Rear blocked' and m.phase=='Retreat' else 100]
            m.tick(t,checks,ranges,obs)
            c.tick(t)
        state=m.state(checks)
        state.pop('nonce')
        return dict(state,scenario=case,seconds=round(t,2),pulses=len(wheel),armSteps=mega.position,
                    water=sum(r['ml'] for r in m.results),pumpActive=mega.op=='PULSE')
    finally:db.close()

if __name__=='__main__':
    for case in CASES:
        d=run(case)
        print(case,d['phase'],d['reason'],d['water'],d['seconds'])
