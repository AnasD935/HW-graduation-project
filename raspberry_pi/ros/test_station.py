import json
import tempfile
import time
import unittest
from pathlib import Path
from controller import DEFAULT,validate,moisture
from station import Station
from mega_sim import fixture,Mega,simulate


class Tests(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root=Path(folder.name)
        self.db=fixture()
        self.addCleanup(self.db.close)
        self.m=Mega()
        self.s=Station(self.db,self.m.send,self.root,self.root,self.root/'approved.json')
        self.c=self.s.cycle
        self.prime()
        self.cmd=dict(op="water",tag=1,confirmed=True,owner="test",nonce=self.s.nonce)

    def prime(self,t=0):
        for line in self.m.tick(t):
            self.c.receive(line,t)

    def write(self,name,payload):
        (self.root/name).write_text(json.dumps(payload))

    def arm(self):
        for name in ('calibration.json','approved.json'):
            self.write(name,DEFAULT)
        self.obs=dict(id=1,width=600*50/110,u=640+30*600/110,cx=640,count=5,time=time.time())
        self.write('tag.json',self.obs)

    def run_station(self):
        self.s.command(json.dumps(self.cmd),0)
        self.assertTrue(self.c.active)
        for i in range(1,900):
            t=i/20
            self.s.command(json.dumps(dict(op='keep',owner='test',nonce=self.s.nonce)),t)
            self.prime(t)
            self.c.tick(t)
            if not self.c.active: break

    def test_locked(self):
        self.s.command(json.dumps(self.cmd),0)
        self.assertFalse(self.m.trace)

    def test_draft_invalidates_approval(self):
        self.arm()
        self.write('calibration.json',dict(DEFAULT,steps=70))
        self.s.command(json.dumps(self.cmd),0)
        self.assertFalse(self.m.trace)

    def test_camera_guards(self):
        self.arm()
        for fields in [dict(count=1),dict(id=2),dict(time=0),dict(width=55),dict(u=640)]:
            self.write('tag.json',dict(self.obs,**fields))
            self.s.command(json.dumps(dict(self.cmd,nonce=self.s.nonce)),0)
            self.assertFalse(self.m.trace)

    def test_station(self):
        self.arm()
        self.run_station()
        self.assertEqual(self.c.phase,"Complete")
        self.assertEqual(self.m.position,0)
        self.assertEqual(self.db.execute("select water_delivered_ml from watering_logs").fetchone()[0],10)
        self.assertEqual(self.db.execute("select moisture_pct from sensor_readings").fetchone()[0],20)
        with self.assertRaisesRegex(ValueError,"Repeat"):
            self.c.start(1,DEFAULT,self.m.time)

    def test_measure_only(self):
        self.arm()
        self.db.execute("delete from watering_profiles")
        self.cmd["op"]="measure"
        self.run_station()
        self.assertEqual(self.c.phase,"Complete")
        self.assertFalse(any("PULSE" in x for x in self.m.trace))

    def test_stop_latched(self):
        self.arm()
        self.s.command(json.dumps(self.cmd),0)
        self.s.command('{"op":"stop"}',.1)
        self.assertEqual(self.m.trace[-1],"X")
        self.assertTrue(self.c.fault)
        self.assertFalse(self.c.active)

    def test_no_profile(self):
        self.db.execute("delete from watering_profiles")
        with self.assertRaises(ValueError):
            self.c.start(1,DEFAULT,0)

    def test_wrong_ack(self):
        self.c.start(1,DEFAULT,0)
        self.c.tick(.7)
        self.c.receive("DONE 0 6",.8)
        self.assertEqual(self.c.phase,"DOWN")
        self.c.receive(f"DONE {self.c.seq} 6",.85)
        self.assertTrue(self.c.fault)

    def test_no_water(self):
        for mode in ("Limit","Lost ACK","USB loss","Browser loss","Probe fault","Pump fault","Empty tank"):
            with self.subTest(mode=mode):
                r=simulate(mode)
                self.assertTrue(r["fault"])
                self.assertEqual(r["estimated_ml"],0)
                self.assertEqual(r["wire"][-1],"X")

    def test_skip(self):
        r=simulate("Wet")
        self.assertEqual(r["logs"][0]["outcome"],"skipped")
        self.assertEqual(r["position"],0)

    def test_adc_and_bounds(self):
        self.assertEqual(moisture(400,dict(DEFAULT,dry=200,wet=600)),50)
        for c in [dict(DEFAULT,dry=300),dict(DEFAULT,steps=2000),dict(DEFAULT,flow=0),dict(DEFAULT,wet=float('nan'))]:
            self.assertRaises(ValueError,validate,c)

    def test_bad_telemetry(self):
        self.c.receive("TELEM WATER NA BATTERY_V 8",0)
        self.assertRaises(ValueError,self.c.start,1,DEFAULT,0)
        self.assertRaises(ValueError,self.c.start,1,DEFAULT,8)

    def test_disappearing_pot(self):
        self.arm()
        self.s.command(json.dumps(self.cmd),0)
        self.write('tag.json',None)
        self.c.tick(.75)
        self.assertTrue(self.c.fault)
        self.assertFalse(any("DOWN" in x for x in self.m.trace))
