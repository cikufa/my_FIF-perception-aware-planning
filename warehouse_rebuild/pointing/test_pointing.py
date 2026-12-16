"""Offline checks using a synthetic route and a smooth angular potential."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.interpolate import BSpline

import angles
import fif


def route():
    raw = np.zeros((100, 17))
    raw[:, 0] = np.arange(100) / 10
    raw[:, 4] = -raw[:, 0]
    raw[:, 8] = .01 * np.sin(raw[:, 0])
    raw[:, 12] = 1 + raw[:, 0]
    return raw


class PointingTests(unittest.TestCase):
    def test_forward_unwrap_and_stationary(self):
        raw = route()
        raw[2, 4:9] = raw[1, 4:9]
        yaw, pitch = angles.forward(raw).T
        np.testing.assert_allclose(pitch, 0)
        self.assertLess(np.max(abs(np.diff(yaw))), .01)
        self.assertEqual(yaw[1], yaw[0])
        self.assertEqual(yaw[-1], yaw[-2])
        raw[10, 0] = raw[9, 0]
        with self.assertRaises(ValueError):
            angles.forward(raw)

    def test_field_only_changes_angles(self):
        raw = route()
        initial = angles.forward(raw)

        class Field:
            threshold = 1.
            objective = "synthetic"
            layer = "synthetic"

            def query(self, centers, views):
                np.testing.assert_array_equal(centers, raw[:, [4, 8, 12]])
                delta = views - [np.pi+.4, .3]
                return np.c_[np.ones(len(centers)), (delta**2).sum(axis=1), 2*delta]

        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            angles.save(folder, raw, initial)
            fif.plan(Field(), np.loadtxt(folder / "stamped_Twc.txt"), folder)
            planned = np.loadtxt(folder / "stamped_Twc.txt")
            cols = [0, 4, 8, 12]
            np.testing.assert_array_equal(planned[:, cols], raw[:, cols])
            final = angles.extract(planned)
            np.testing.assert_allclose(final[[0, -1]], initial[[0, -1]])
            self.assertGreater(final[50, 1], .1)
            with np.load(folder / "polynomial.npz") as p:
                spline = BSpline(p["knots"], p["coefficients"], int(p["degree"]))
                np.testing.assert_allclose(spline(raw[:, 0]), final, atol=1e-12)
            stats = json.loads((folder / "fif.json").read_text())
            self.assertLess(stats["final_cost"], stats["initial_cost"])


if __name__ == "__main__":
    unittest.main()
