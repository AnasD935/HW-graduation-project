"""Exercise bridge.main with fake ROS entities and a byte-level serial endpoint."""
import json
import sys
import time
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock,patch
from pathlib import Path
import bridge
from controller import DEFAULT
from station import Station
from mega_sim import fixture,Mega

class SerialIntegration(unittest.TestCase):
    def test_bridge_lifecycle(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            db=fixture()
            self.addCleanup(db.close)
            for f in ('calibration.json','approved.json'):
                (root/f).write_text(json.dumps(DEFAULT))
            (root/'tag.json').write_text(json.dumps(dict(time=time.time(),id=1,count=6,cx=640,u=640+30*600/110,width=600*50/110)))
            mega=Mega()
            writes=[]
            incoming=bytearray()
            callbacks={}
            timers={}
            pubs={}
            node=MagicMock()
            node.create_subscription.side_effect=lambda typ,key,fn,n:callbacks.update({key:fn})
            node.create_timer.side_effect=lambda dt,fn:timers.update({dt:fn})
            node.create_publisher.side_effect=lambda typ,key,n:pubs.setdefault(key,MagicMock())
            ros=MagicMock()
            ros.create_node.return_value=node
            serial=MagicMock()
            wire=serial.Serial.return_value.__enter__.return_value
            def write(data):
                line=data.decode().strip()
                writes.append(line)
                if not line.startswith("W "): mega.send(line)
                return len(data)
            def read(_):
                data=bytes(incoming)
                incoming.clear()
                return data
            wire.write.side_effect=write
            wire.read.side_effect=read
            def spin(_):
                def step(t):
                    now.return_value=t
                    lines=mega.tick(t)+['ID VIRABOT_PI_1 1','SENS 80 9 70 80']
                    incoming.extend(('\r\n'.join(lines)+'\r\n').encode())
                    timers[.02]()
                step(0)
                manual=callbacks['/virabot/pi_cmd']
                manual(SimpleNamespace(data="strafe_left"))
                self.assertEqual(writes[-1],"X")
                manual(SimpleNamespace(data="forward"))
                self.assertEqual(writes[-1],"W forward")
                step(.4)
                self.assertEqual(writes[-1],"X")
                request=callbacks['/virabot/station/request']
                def command(op):
                    timers[.3]()
                    snapshot=json.loads(pubs['/virabot/station/state'].publish.call_args.args[0].data)
                    request(SimpleNamespace(data=json.dumps(dict(nonce=snapshot["nonce"],owner="test",tag=1,confirmed=True,op=op))))
                    return snapshot
                command("water")
                manual(SimpleNamespace(data="forward"))
                self.assertEqual(writes[-1],"X")
                for i in range(9,501):
                    step(i/20)
                    state=command("keep")
                    if not state['active']:break
                self.assertEqual(state['phase'],'Complete',state)
                self.assertEqual(writes.count("W forward"),1)
                self.assertEqual(state['estimated_ml'],10)
                self.assertEqual(mega.position,0)
            ros.spin.side_effect=spin
            def new_station(db,send):
                return Station(db,send,root,root,root/'approved.json')
            modules={'rclpy':ros,'serial':serial,'std_msgs':MagicMock(),'std_msgs.msg':SimpleNamespace(String=SimpleNamespace,Float32=SimpleNamespace)}
            with patch.dict(sys.modules,modules),patch.dict("os.environ",VIRABOT_STATION="1"),patch("station.Station",new_station),patch('sqlite3.connect',return_value=db),patch.object(sys,'argv',['bridge','fake']),patch.object(bridge.time,'monotonic',return_value=0) as now:
                bridge.main()
