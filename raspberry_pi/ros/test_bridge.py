import unittest
from bridge import Gate, telemetry

class TestBridge(unittest.TestCase):
    def setUp(self):
        self.g = Gate()
        self.g.observe('ID VIRABOT_PI_1 0',10)

    def test_id(self):
        self.assertEqual(Gate().command('forward',0),[])
        self.assertEqual(self.g.command('forward',13),[])

    def test_release(self):
        self.assertEqual(self.g.command('forward',10),['W forward'])
        self.assertEqual(self.g.command('stop',10.1),['X'])

    def test_timeout(self):
        self.g.command('left',10)
        self.g.command('left',10.2)
        self.assertEqual(self.g.expire(10.4),[])
        self.assertEqual(self.g.expire(10.6),['X'])
        self.assertEqual(self.g.expire(11),[])

    def test_switch(self):
        self.g.command('backward',10)
        self.assertEqual(self.g.command('arm_up',10.1),['X','A up'])
        self.assertEqual(self.g.command('W forward',10.2),['X'])

    def test_pump(self):
        self.assertEqual(self.g.command('pump_on',10),['X'])
        self.g.observe('ID VIRABOT_PI_1 1',11)
        self.assertEqual(self.g.command('pump_on',11),['P ON'])

    def test_sensors(self):
        self.assertEqual(telemetry('TELEM WATER 40.1 BATTERY_V 12.2'),dict(water_level=40.1,battery_v=12.2))
        self.assertEqual(telemetry('TELEM WATER NA BATTERY_V 11'),dict(battery_v=11))
        self.assertEqual(telemetry('TELEM WATER 101 BATTERY_V nan'),{})
        self.assertEqual(telemetry('bad'),{})

if __name__ == '__main__':
    unittest.main()
