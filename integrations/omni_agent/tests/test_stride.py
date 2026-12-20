"""Leg-stride odometer: foot kinematics and the accumulated fore-aft path."""
import math
import unittest

from go2_runtime.go2.stride import LEGS, StrideOdometer, foot_x

NAMES = [f'{leg}_{joint}_joint' for leg in LEGS for joint in ('hip', 'thigh', 'calf')]


def sample(thigh, calf):
    return [v for _ in LEGS for v in (0.0, thigh, calf)]


class StrideOdometerTests(unittest.TestCase):
    def test_standing_foot_sits_under_the_hip(self):
        self.assertAlmostEqual(foot_x(0.8, -1.5), -0.016, delta=0.01)

    def test_a_still_robot_adds_nothing(self):
        odometer = StrideOdometer(scale=1.0)
        for i in range(50):
            self.assertTrue(odometer.update(NAMES, sample(0.8, -1.5), i * 0.02))
        self.assertEqual(odometer.distance_m, 0.0)
        self.assertEqual(odometer.at, 49 * 0.02)

    def test_path_is_the_scaled_fore_aft_sweep_of_the_feet(self):
        odometer = StrideOdometer(scale=0.5)
        # One full thigh swing back and forth: each foot sweeps 2 x |dx| of the half swing.
        swing = [0.8 + 0.2 * math.sin(2 * math.pi * k / 50) for k in range(51)]
        for k, thigh in enumerate(swing):
            odometer.update(NAMES, sample(thigh, -1.5), k * 0.02)
        half = abs(foot_x(1.0, -1.5) - foot_x(0.6, -1.5))
        self.assertAlmostEqual(odometer.distance_m, 0.5 * 2 * half, delta=0.002)

    def test_glitches_and_bad_samples_are_skipped(self):
        odometer = StrideOdometer(scale=1.0)
        odometer.update(NAMES, sample(0.8, -1.5), 0.0)
        odometer.update(NAMES, sample(2.0, -1.5), 0.02)       # a 1.2 rad jump in 20 ms: glitch
        self.assertEqual(odometer.distance_m, 0.0)
        self.assertFalse(odometer.update(NAMES[:6], sample(0.8, -1.5)[:6], 0.04))
        self.assertFalse(odometer.update(NAMES, sample(float('nan'), -1.5), 0.06))
        self.assertEqual(odometer.at, 0.02, 'unusable samples do not count as fresh feedback')


if __name__ == '__main__':
    unittest.main()
