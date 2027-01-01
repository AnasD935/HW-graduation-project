import unittest
import sqlite3
from pathlib import Path
from tempfile import TemporaryDirectory
import os
import dashboard
from unittest.mock import patch
import live_frame

class WebData(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path=Path(tmp.name)/"test.db"
        db=sqlite3.connect(self.path)
        db.executescript("""
          create table plants(id,scientific_name,local_name_ar);
          create table pot_identity(aruco_id,plant_id,identified_utc);
          create table pending_identity(aruco_id,reason,captured_utc);
          create table watering_profiles(id);
          create table sensor_readings(id,aruco_id,plant_id,measured_at_utc,moisture_pct,raw_adc);
          create table watering_logs(id,aruco_id,plant_id,logged_at_utc,moisture_before_pct,moisture_after_pct,water_delivered_ml,outcome,reason);
          insert into plants values(1,'Marigold','Test');
          insert into pot_identity values(2,1,'2026-01-01');
          insert into sensor_readings values(1,2,1,'2026-01-01',0,200);
          insert into watering_logs values(1,2,1,'2026-01-02',0,32,40,'completed',null);
          insert into watering_logs values(2,2,1,'2026-01-03',0,null,0,'failed','empty');
          insert into watering_logs values(3,2,1,'2026-01-04',0,null,0,'skipped',null);
        """)
        db.close()

    def test_summary(self):
        out=dashboard.records(self.path,"/api/summary",{})
        self.assertEqual((out["cycles"],out["volume"],out["alerts"][0]["reason"]),(1,40,"empty"))
        self.assertEqual(dashboard.plants(self.path)[0]["logged_at_utc"],"2026-01-02")

    def test_history(self):
        out=dashboard.records(self.path,"/api/history",{"tag":["2"],"kind":["Reading"]})
        self.assertEqual([r["moisture"] for r in out["rows"]],[0])
        with self.assertRaises(ValueError):
            dashboard.records(self.path,"/api/history",{"page":["-1"]})

    def test_stale(self):
        path=self.path.with_suffix(".jpg")
        with patch.object(live_frame,"FRAME",path):
            path.write_bytes(b"test")
            self.assertEqual(live_frame.read(),b"test")
            os.utime(path,(1,1))
            self.assertIsNone(live_frame.read())
