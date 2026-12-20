import importlib.util
from pathlib import Path
import unittest


spec = importlib.util.spec_from_file_location('control_core', Path(__file__).resolve().parents[1] / 'control_core.py')
core = importlib.util.module_from_spec(spec)
spec.loader.exec_module(core)


class Pwm180FeedbackTests(unittest.TestCase):
    def test_full_range_acknowledges_new_ceiling(self):
        self.assertIsNotNone(core.feedback('T,100,2,180,-180,180,-180,0'))
        self.assertIsNotNone(core.feedback('T,100,2,160,-160,160,-160,0'))
        self.assertIsNone(core.feedback('T,100,2,181,0,0,0,0'))

    def test_sensor_feedback_accepts_real_pwm180_and_rejects_out_of_range(self):
        self.assertIsNotNone(core.sensor_feedback('S,100,7,0,0,12000,100,180,-180,180,-180,0'))
        self.assertIsNone(core.sensor_feedback('S,100,7,0,0,12000,100,181,0,0,0,0'))


if __name__ == '__main__':
    unittest.main()
