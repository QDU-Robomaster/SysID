"""Synthetic PIT1 captures with independent clocks and analytic accelerations."""
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pitch_fit import fit_pitch, read_pitch


class PitchFitTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.t = np.arange(1001) / 500
        self.rng = np.random.default_rng(42)

    def capture(self, name, q, w, a, noise=0, command=4):
        torque = (-0.42 * np.sin(q - 0.37) + 0.008 * a + 0.057 * w
                  + 0.031 * np.tanh(w / 0.15) + self.rng.normal(0, noise, len(w)))
        rows = np.column_stack((self.t, q, w, torque, q + 0.02, 1.1 * w))
        path = self.root / name
        path.write_bytes(struct.pack("<4I", 0x31544950, command, len(w), 24)
                         + rows.astype("<f4").tobytes())
        return path

    def line(self, speed, command=3):
        w = np.full_like(self.t, speed)
        return self.capture(str(speed), -0.12 + speed * (self.t - 1), w, 0, 0.0001, command)

    def test_joint(self):
        sweeps = [self.line(v) for v in (0.14, -0.14)]
        friction = [self.line(v, 5) for v in (-0.25, 0.25, -0.08, 0.08)]
        sine = []
        for freq in (1, 3):
            k = 2 * np.pi * freq
            q = 0.1 * np.sin(k * self.t)
            sine.append(self.capture(str(freq), q - 0.12, 0.1 * k * np.cos(k * self.t),
                                     -k**2 * q, 0.0001))
        result = fit_pitch(sweeps + sine + friction)
        json.dumps(result, allow_nan=False)
        self.assertEqual(len(result["files"]), 8)
        g = result["gravity"]
        self.assertAlmostEqual(g["gravity_sin"], -0.42 * np.cos(-0.37), delta=0.001)
        self.assertAlmostEqual(g["gravity_cos"], -0.42 * np.sin(-0.37), delta=0.001)
        self.assertAlmostEqual(g["pit_lc"], 0.42, delta=0.001)
        self.assertAlmostEqual(g["pit_theta"], -0.37, delta=0.001)
        self.assertAlmostEqual(result["sine"]["J"], 0.008, delta=0.00002)
        for key in ("sine", "friction"):
            fit = result[key]
            self.assertAlmostEqual(fit["B"], 0.057, delta=0.001)
            self.assertAlmostEqual(fit["Fc"], 0.031, delta=0.001)
            self.assertGreater(fit["r2"], 0.999)
            self.assertLess(fit["residual_rmse_Nm"], 0.001)

    def test_single_speed(self):
        result = fit_pitch([self.line(0.1), self.line(-0.1)])
        self.assertIsNone(result["friction"]["B"])
        self.assertIsNone(result["friction"]["Fc"])
        self.assertTrue(result["gravity"]["warnings"])
        self.assertAlmostEqual(result["gravity"]["pit_lc"], 0.42, delta=0.001)

    def test_friction_only(self):
        result = fit_pitch([self.line(v, 5) for v in (-0.3, 0.3, -0.1, 0.1)])
        self.assertAlmostEqual(result["friction"]["B"], 0.057, delta=0.001)
        self.assertAlmostEqual(result["friction"]["Fc"], 0.031, delta=0.001)

    def test_bad_inputs(self):
        path = self.line(0.1)
        command, rows = read_pitch(path)
        self.assertEqual(command, 3)
        self.assertEqual(rows.shape, (1001, 6))
        raw = path.read_bytes()
        for bad in (raw[:8], raw[:-1], b"xxxx" + raw[4:], raw[:12] + bytes(4) + raw[16:],
                    raw[:40] + bytes(4) + raw[44:],
                    raw[:28] + struct.pack("<f", np.nan) + raw[32:]):
            path.write_bytes(bad)
            with self.assertRaises(ValueError):
                read_pitch(path)


if __name__ == "__main__":
    unittest.main()
