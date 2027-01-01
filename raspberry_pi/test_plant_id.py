import unittest
from unittest.mock import patch,Mock
import tempfile
import numpy as np
import plant_id as p


def frame(tag):
    img = np.full((360,360,3),255,np.uint8)
    a = p.cv2.aruco
    draw = a.generateImageMarker if hasattr(a,"generateImageMarker") else a.drawMarker
    img[60:300,60:300,:] = draw(p.DICT,tag,240)[:,:,None]
    return img


class Visits(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = p.Path(temp.name)/"copy.db"
        with p.sqlite3.connect(self.path) as dest:
            dest.executescript(p.DB.with_name("schema.sql").read_text(encoding="utf8"))
        dest.close()
        self.db = p.connect(self.path)
        self.addCleanup(lambda:self.db.close())
        with self.db:
            self.db.execute("DELETE FROM pot_identity")
            self.db.execute("DELETE FROM pending_identity")
            self.db.execute("DELETE FROM sensor_readings")
        env = patch.dict(p.os.environ,PLANTNET_API_KEY="test-only")
        env.start()
        self.addCleanup(env.stop)
        api = patch.object(p.requests,"post")
        self.post = api.start()
        self.addCleanup(api.stop)
        self.reply()

    def reply(self,name="Tagetes erecta",score=.95):
        self.post.return_value = Mock(status_code=200)
        self.post.return_value.json.return_value={"results":[{"score":score,"species":{"scientificNameWithoutAuthor":name}}]}

    def test_restart_offline(self):
        first = p.visit(self.db,frame(1))
        self.assertEqual(first["source"],"plantnet")
        self.db.close()
        self.db = p.connect(self.path)
        self.post.side_effect = AssertionError("network forbidden")
        with patch.dict(p.os.environ,PLANTNET_API_KEY=""):
            second = p.visit(self.db,frame(1))
        self.assertEqual(second["source"],"sqlite")
        self.assertEqual(second["scientific_name"],"Tagetes erecta")
        self.assertEqual(self.post.call_count,1)

    def test_two_pots(self):
        a,b = [p.visit(self.db,frame(t)) for t in (1,2)]
        self.assertEqual(a["plant_id"],b["plant_id"])
        self.db.execute("INSERT INTO sensor_readings(plant_id,aruco_id,raw_adc) VALUES(?,1,333)",(a["plant_id"],))
        self.assertIsNone(p.lookup(self.db,2)["last_reading"])
        self.assertEqual(p.lookup(self.db,1)["last_reading"]["raw_adc"],333)

    def test_retry(self):
        self.post.side_effect = p.requests.Timeout()
        self.assertEqual(p.visit(self.db,frame(3))["reason"],"network_error")
        self.post.side_effect = None
        self.reply("New species")
        self.assertEqual(p.retry(self.db,3)["scientific_name"],"New species")
        self.assertEqual(self.db.execute("select count(*) from pending_identity").fetchone()[0],0)

    def test_low(self):
        self.reply(score=.4)
        self.assertEqual(p.visit(self.db,frame(2))["reason"],"low_confidence")
        self.assertEqual(p.lookup(self.db,2)["status"],"pending")

    def test_ambiguous(self):
        for f in (np.hstack([frame(1),frame(2)]),np.zeros_like(frame(1))):
            self.assertEqual(p.visit(self.db,f)["status"],"need_one_marker")
        self.post.assert_not_called()

    def test_no_key(self):
        with patch.dict(p.os.environ,PLANTNET_API_KEY=""):
            self.assertEqual(p.visit(self.db,frame(1))["reason"],"missing_api_key")
        self.post.assert_not_called()


if __name__=="__main__":
    unittest.main()
