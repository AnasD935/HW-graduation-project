import json,time,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from bridge import Gate
from station import Station
from mission_port import MissionPort
from controller import DEFAULT
from mission_sim import run,CASES,fixture

class Node:
    def create_publisher(self,cls,name,depth):
        self.state=name
        return self
    def create_subscription(self,cls,name,fn,depth):
        self.subscribe=name
        self.request=lambda **args:fn(cls(data=json.dumps(args)))
    def create_timer(self,period,fn):self.timer=fn
    def publish(self,msg):self.data=json.loads(msg.data)

class TestMission(unittest.TestCase):
    def test_scenarios(self):
        for case in CASES:
            with self.subTest(case=case):
                d=run(case)
                self.assertFalse(d['active'] or d['pumpActive'] or d['motion'])
                if case in ('Normal','Detour'):
                    self.assertEqual(d['phase'],'Complete')
                    self.assertEqual([(x['id'],x['ml']) for x in d['results']],[(2,0),(1,10),(3,10)])
                    self.assertEqual(d['armSteps'],0)
                    self.assertEqual(d['target'],4)
                    self.assertEqual(any(e['phase']=='Avoid' for e in d['events']),case=='Detour')
                else:
                    self.assertTrue(d['reason'])
                    self.assertEqual(d['water'],0)
                    self.assertEqual(d['phase'],'Idle' if case=='Empty tank' else 'Stopped')

    def test_serial_fragments(self):
        from serial_lab import VirtualWire
        wire=VirtualWire()
        wire.feed(b'W right\r\nX\nVC 321 RE')
        wire.feed(b'AD 0\n')
        self.assertEqual(wire.seen,['W right','X','VC 321 READ 0'])
        self.assertIn(b'DONE 321 700',wire.tick(.1))

    def test_ros_port(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path=Path(folder.name)
        db=fixture()
        self.addCleanup(db.close)
        db.executemany('INSERT INTO pot_identity(aruco_id,plant_id,score) VALUES(?,1,1)',[(2,),(3,)])
        wire=[]
        s=Station(db,wire.append,path,path,path/'approved.json')
        node=Node()
        g=Gate()
        t=time.monotonic()
        port=MissionPort(node,SimpleNamespace,s,g,[t,[100]*4],wire.extend)
        self.addCleanup(port.log.db.close)
        node.timer()
        self.assertEqual(node.state,'/virabot/mission/state')
        self.assertEqual(node.subscribe,'/virabot/mission/request')
        def start():
            node.request(op='start',nonce=node.data['nonce'],owner='browser',confirmed=True)
        start()
        self.assertFalse(port.m.active)
        self.assertFalse(wire)
        for file in ('approved','calibration'):
            (path/(file+'.json')).write_text(json.dumps(DEFAULT))
        (path/'mission.json').write_text(json.dumps(dict(commissioned=True,home=4,homeRange=450,dropSteps=[100,200,300],calibration=DEFAULT)))
        (path/'vision.json').write_text(json.dumps(dict(time=time.time(),marker=None,home=4)))
        g.observe('ID VIRABOT_PI_1 1',t)
        for line in ('CAP2 1 1','TELEM WATER 75 BATTERY_V 12'):
            s.cycle.receive(line,t)
        node.timer()
        self.assertTrue(all(node.data['checks'].values()),node.data)
        start()
        port.tick(time.monotonic())
        self.assertEqual(wire[-1],'W right')
        reboot=MissionPort(Node(),SimpleNamespace,s,g,[t,[100]*4],wire.extend)
        self.assertTrue(reboot.m.locked)
        self.assertFalse(reboot.m.active)
        self.assertEqual(reboot.m.phase,'Interrupted')
        self.assertEqual(reboot.log.history()[0]['target'],2)
        reboot.log.db.close()
        node.request(op='stop')
        self.assertEqual(wire[-1],'X')
        self.assertTrue(port.m.locked)
        node.timer()
        start()
        self.assertFalse(port.m.active)
