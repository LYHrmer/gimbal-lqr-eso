"""Exercise the offline CLI end to end with synthetic recordings."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np

from tools.actuator_timing import load_stress_timing
from tools.gimbal_log import SHORT, SYSI

if __package__:
    from . import test_gimbal_fit, test_gimbal_log
else:
    import test_gimbal_fit
    import test_gimbal_log


CLI = Path(__file__).resolve().parents[1] / "tools" / "analyze_gimbal_log.py"


class AnalyzeGimbalLogTests(unittest.TestCase):
    # Reuse the packed recording and its CSV twin without inheriting loader tests.
    setUp = test_gimbal_log.GimbalLogTests.setUp
    sysi_rows = test_gimbal_log.GimbalLogTests.sysi_rows
    write_csv = test_gimbal_log.GimbalLogTests.write_csv

    def analyze(self, source, *options, error=None):
        output = self.root / "analysis"
        result = subprocess.run(
            [sys.executable, "-B", CLI, "--axis", "yaw", "--input", source,
             "--output", output, *options], cwd=self.root, text=True, capture_output=True)
        self.assertEqual(result.returncode, 2 if error else 0, result.stderr)
        if error:
            self.assertIn(error, result.stderr)
        return output if error else Path(result.stdout.splitlines()[0]).parent

    def test_replay_embeds_aligned_data_and_refuses_to_overwrite(self):
        self.sysi_rows(pitch=False)
        args = (self.buf, "--header", self.hdr, "--replay")
        output = self.analyze(*args)
        with (output / "input.csv").open() as file:
            rows = list(csv.DictReader(file))
        html = (output / "input.html").read_text(encoding="utf-8")
        data, _ = json.JSONDecoder().raw_decode(html.split("const data=", 1)[1])
        report = output / "report.json"
        self.assertEqual(data["quality"], json.loads(report.read_text())["input"])
        self.assertEqual(len(rows), 12)
        self.assertEqual(data["t_s"], [float(row["t_s"]) for row in rows])
        self.assertEqual(data["stage"], [int(row["stage"]) for row in rows])
        self.assertTrue(data["clipped"][2])
        report.write_text("keep me")
        repeated = self.analyze(*args)
        self.assertEqual(repeated, self.root / "analysis-2")
        self.assertTrue((repeated / "input.html").is_file())
        self.assertEqual(json.loads((repeated / "report.json").read_text())["input"], data["quality"])
        self.assertEqual(report.read_text(), "keep me")

    def compare(self, rows, **kwargs):
        self.write_csv(SYSI, rows)
        return self.analyze(self.buf, "--header", self.hdr, "--compare", self.path,
                            "--second-torque-limit-nm", "2.5", **kwargs)

    def test_reference_mismatch_rejected_before_publishing(self):
        rows = self.sysi_rows(pitch=False)
        rows[5][SYSI.index("cmd_torque_nm")] += .01  # Distinct measured trial.
        rows[5][SYSI.index("ref_angle_rad")] += .001
        output = self.compare(rows, error="reference trajectories differ")
        self.assertFalse(output.exists())

    def test_same_record_in_two_formats_is_not_a_repeat(self):
        self.compare(self.sysi_rows(pitch=False), error="distinct SYSI trials")

    def test_same_relative_reference_exposes_tracking_torque_tradeoff(self):
        rows = self.sysi_rows(pitch=False)
        for row in rows:
            row[SYSI.index("cmd_torque_nm")] *= .5
            row[SYSI.index("ins_angle_rad")] *= 2.
            row[SYSI.index("ins_gyro_rad_s")] *= 2.
        output = self.compare(rows)
        tracking = json.loads((output / "report.json").read_text())["tracking"]
        self.assertTrue(tracking["tracking_regressed"])
        self.assertGreater(tracking["change_percent"]["angle_rmse_deg"], 0)
        self.assertAlmostEqual(tracking["change_percent"]["command_rms_nm"], -50.)
        self.assertEqual(tracking["baseline"]["clipped_count"], 1)
        self.assertEqual(tracking["candidate"]["clipped_count"], 0)

    def timing_logs(self, *seeds):
        paths = []
        for seed in seeds:
            log = test_gimbal_fit.actuator(seed, delay=3, tau_ms=4.5)
            self.write_csv(SHORT, zip(range(len(log.t_s)), np.diff(log.t_s, prepend=0.),
                                      log.t_s, log.angle_rad, log.velocity_rad_s,
                                      log.command, log.command, log.feedback))
            paths.append(self.path.rename(self.root / f"log-{seed}.csv"))
        return paths

    def test_cross_validation_cli_preserves_input_order_and_stays_diagnostic(self):
        logs = self.timing_logs(1, 2, 3)
        output = self.root / "timing.json"
        cmd = [sys.executable, "-B", CLI.with_name("cross_validate_timing.py"),
               "--axis", "yaw", "--output", output, "--input", *logs]
        wrong = subprocess.run([*cmd, "--header", self.hdr], cwd=self.root, capture_output=True)
        self.assertEqual(wrong.returncode, 2)
        self.assertFalse(output.exists())
        result = subprocess.run(cmd, cwd=self.root, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(output.read_text())
        self.assertEqual(report["schema"], "gimbal.timing-cv.v1")
        self.assertEqual(len(report["captures"]), 3)
        self.assertEqual(report["summary"]["lag_wins"], 6)
        self.assertEqual(report["folds"][1]["validation_indices"], [0, 2])
        self.assertNotIn(str(self.root), output.read_text())
        with self.assertRaises(ValueError):
            load_stress_timing(output, .001, axis="yaw")
        output.write_text("keep me")
        repeat = subprocess.run(cmd, cwd=self.root, capture_output=True, text=True)
        self.assertEqual(repeat.returncode, 0, repeat.stderr)
        self.assertEqual(Path(repeat.stdout.splitlines()[0]), self.root / "timing-2.json")
        self.assertEqual(json.loads((self.root / "timing-2.json").read_text()), report)
        self.assertEqual(output.read_text(), "keep me")

    def test_frozen_validation_report_loads_as_timing_stress(self):
        train, validation = self.timing_logs(1, 2)
        report = self.analyze(train, "--validation", validation) / "report.json"
        self.assertEqual(load_stress_timing(report, .001, axis="yaw"), (3, 4.5))
        with self.assertRaises(ValueError):
            load_stress_timing(report, .002)
        with self.assertRaises(ValueError):
            load_stress_timing(report, .001, axis="pitch")
        raw = report.read_text()
        for key, value in (("unit", "rpm"), ("axis", "pitch"), ("signal_sha256", "abc")):
            altered = json.loads(raw)
            altered["input"][key] = value
            report.write_text(json.dumps(altered))
            with self.assertRaises(ValueError):
                load_stress_timing(report, .001)


if __name__ == "__main__":
    unittest.main()
