import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from audit_rate_motor_chain import motor_axes


class InverseMixerTest(unittest.TestCase):
    def test_independent_axes_and_collective(self):
        for reverse in (False, True):
            for thrust in (-.2, .2):
                for roll, pitch, yaw in ((.12, -.08, .03), (-.05, .1, -.07)):
                    y = yaw if reverse else -yaw
                    mixed = (thrust-roll+pitch-y, thrust-roll-pitch+y,
                             thrust+roll+pitch+y, thrust+roll-pitch-y)
                    motors = [1130+(v+1)*435 for v in mixed]
                    recovered = motor_axes(motors, 1130, 2000, reverse)
                    for actual, expected in zip(recovered, (roll, pitch, yaw)):
                        self.assertAlmostEqual(expected, actual)

    def test_equal_motors_no_axis_command(self):
        self.assertEqual((0,0,0), motor_axes([1600]*4, 1130, 2000, False))

    def test_invalid_range(self):
        with self.assertRaises(ValueError):
            motor_axes([1600]*4, 2000, 1130, False)


if __name__ == '__main__':
    unittest.main()
