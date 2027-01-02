from pathlib import Path
import json,math,unittest
from ros.navigation import HOME,plan,segment
W=Path(__file__).parent/'webots/runs'
class Navigation(unittest.TestCase):
    def test_paths(self):
        boxes=[(0,0,.15,.15)]
        route=plan((0,-1),(0,1),boxes)
        self.assertTrue(route and all(segment(a,b,boxes) for a,b in zip(route,route[1:])))
        self.assertIsNone(plan((0,-1),(0,0),boxes))
    def test_reports(self):
        for case in ('normal','dynamic','heights','slip','blocked','pump','missing','drift'):
            with self.subTest(case=case):
                d=json.loads((W/case/'report.json').read_bytes())
                self.assertEqual(d['case'],case)
                self.assertEqual(d['controller'],'ros.autonomous.Mission')
                if case in ('blocked','pump','missing','drift'):
                    self.assertEqual((d['status'],d['total_ml']),('Stopped',0))
                    continue
                self.assertGreater(d['minimum_gap'],0)
                self.assertEqual(d['status'],'Complete')
                self.assertEqual([(p['id'],p['ml']) for p in d['results']],[(2,0),(1,10),(3,10)])
                self.assertLess(math.dist(d['trace'][-1][1:3],HOME),.01)
                for p in d['results']:
                    self.assertLessEqual(abs(d['pots'][p['id']-1][3]*1000-p['soil_mm']),5)
                if case=='dynamic':self.assertIn('Replan',[e['phase'] for e in d['events']])
if __name__=='__main__':unittest.main()
