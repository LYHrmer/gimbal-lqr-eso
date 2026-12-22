"""Synthetic closed-loop records for the offline periodic injection reader."""
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import analyze_loop_log as reader


def encode(rows):
    buf = io.StringIO()
    np.savetxt(buf, rows, delimiter=",", header=",".join(reader.HEADER), comments="")
    return buf.getvalue().encode()


def closed_loop(tones):
    time = np.arange(6000)/1000.
    d = sum(.001*np.sin(2*np.pi*f*time) for f in tones)
    return response(d)[2000:]


def response(d):
    # Unknown to the analyzer, the plant has G(z)=0.087/(z-0.97) and u=-y.
    time = np.arange(len(d))/1000.
    u = np.zeros_like(d)
    for k in range(1, len(d)):
        u[k] = .97*u[k-1] - .087*(u[k-1]+d[k-1])
    return np.column_stack((time, d, u, u+d, np.zeros_like(d), np.ones_like(d)))


class LoopLogTests(unittest.TestCase):
    def test_cli_crosscheck_against_discrete_transfer_function(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"input.csv"
            dest = Path(folder)/"report.json"
            cmd = [sys.executable, reader.__file__, str(path), "--min-rms-nm", "1e-6",
                   "--output", str(dest)]
            path.write_bytes(encode(closed_loop(reader.DEFAULT_BINS)))
            subprocess.run(cmd, capture_output=True, check=True)
            report = json.loads(dest.read_text())
            self.assertEqual(report["gain_crossover_brackets_hz"], [[13., 14.]])
            for row in report["lines"]:
                self.assertEqual(row["rejected"], [])
                expected = .087/(np.exp(2j*np.pi*row["hz"]/1000)-.97)
                self.assertAlmostEqual(row["loop_db"], 20*np.log10(abs(expected)), places=8)
                self.assertAlmostEqual(row["phase_deg"], np.angle(expected, deg=True), places=8)
            path.write_bytes(encode(closed_loop([5, 8, 10])))
            self.assertEqual(subprocess.run(cmd, capture_output=True).returncode, 1)
            self.assertEqual(json.loads(dest.read_text())["gain_crossover_brackets_hz"], [])

    def test_periodic_inverted_prbs_and_unexcited_even_bin(self):
        # 127 clocks followed by their negatives, 40 samples per clock.
        half = np.random.default_rng(5).choice([-.01, .01], 127)
        period = np.repeat(np.r_[half, -half], 40)
        rows = response(np.tile(period, 5))[len(period):]
        report = reader.analyze(encode(rows), 1e-7, period_samples=len(period),
                                bins=[130, 131, 133, 135, 137])
        self.assertIn("weak_injection", report["lines"][0]["rejected"])
        np.testing.assert_allclose(report["gain_crossover_brackets_hz"], [[133/10.16, 135/10.16]])

    def test_missing_and_sparse_lines_never_bridge_crossing(self):
        raw = encode(closed_loop([10, 12, 14, 20]))
        report = reader.analyze(raw, 1e-6, bins=[12, 13, 14])
        self.assertEqual(report["gain_crossover_brackets_hz"], [])
        self.assertIn("weak_injection", report["lines"][1]["rejected"])
        self.assertIsNone(report["lines"][1]["loop_db"])
        self.assertEqual(reader.analyze(raw, 1e-6, bins=[10, 20])["gain_crossover_brackets_hz"], [])

    def test_incoherence_and_zero_denominator_are_rejected(self):
        rows = closed_loop([13, 14])
        rows[:2000, 2] += .005*np.sin(2*np.pi*13*rows[:2000, 0])
        rows[:, 3] = rows[:, 2] + rows[:, 1]
        report = reader.analyze(encode(rows), 1e-6, bins=[13, 14])
        self.assertIn("low_coherence_controller", report["lines"][0]["rejected"])
        self.assertIn("low_coherence_queue_input", report["lines"][0]["rejected"])
        self.assertEqual(report["lines"][1]["rejected"], [])
        self.assertEqual(report["gain_crossover_brackets_hz"], [])
        rows[:, 2], rows[:, 3] = -rows[:, 1], 0.
        line = reader.analyze(encode(rows), 1e-6, bins=[13])["lines"][0]
        self.assertIn("weak_queue_input", line["rejected"])
        self.assertIsNone(line["phase_deg"])

    def test_invalid_record_or_grid(self):
        base = closed_loop([13, 14])
        for column, value in [(4, 1), (5, 0), (0, 7.), (2, np.nan), (3, .05)]:
            rows = base.copy()
            rows[7, column] = value
            with self.subTest(column=column), self.assertRaises(ValueError):
                reader.analyze(encode(rows), 1e-6)
        raw = encode(base)
        for kwargs in (dict(period_samples=500), dict(sample_hz=990), dict(bins=[500]),
                       dict(bins=[0]), dict(bins=[13, 13]), dict(bins=[14, 13])):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                reader.analyze(raw, 1e-6, **kwargs)
        for bad in (encode(base[:-1]), encode(base[:3000]), raw.replace(b"limited", b"unknown")):
            with self.assertRaises(ValueError):
                reader.analyze(bad, 1e-6)


if __name__ == "__main__":
    unittest.main()
