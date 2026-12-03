import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from speed_estimator import PixelSpeedEstimator


class SpeedEstimatorTests(unittest.TestCase):
    def test_constant_speed_and_smoothing(self):
        speed = PixelSpeedEstimator()
        self.assertIsNone(speed.update(1, 10, 10, 0.0))
        self.assertAlmostEqual(speed.update(1, 20, 10, 1.0), 10)
        self.assertAlmostEqual(speed.update(1, 30, 10, 2.0), 10)

    def test_2d_speed_and_independent_tracks(self):
        speed = PixelSpeedEstimator()
        self.assertIsNone(speed.update(1, 0, 0, 0.0))
        self.assertIsNone(speed.update(2, 0, 0, 0.0))
        self.assertAlmostEqual(speed.update(1, 3, 4, 1.0), 5)
        self.assertAlmostEqual(speed.update(2, 0, 10, 1.0), 10)

    def test_gap_and_backwards_timestamps_reset(self):
        speed = PixelSpeedEstimator()
        self.assertIsNone(speed.update(1, 0, 0, 1.0))
        self.assertIsNone(speed.update(1, 100, 0, 5.0))
        self.assertIsNone(speed.update(1, 110, 0, 4.0))
        self.assertAlmostEqual(speed.update(1, 120, 0, 5.0), 10)

    def test_pruning(self):
        speed = PixelSpeedEstimator()
        speed.update(1, 0, 0, 0.0)
        speed.prune(4.0)
        self.assertIsNone(speed.update(1, 100, 0, 5.0))


if __name__ == "__main__":
    unittest.main()
