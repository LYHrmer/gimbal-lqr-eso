"""Test the native replay with a local fixture, independent of the course repos."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from tools import check_yaw_handoff as yaw
from tools.tune_lqr import design_lqr


class YawHandoffTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.output = self.root / "replay"
        # Exact step responses from a known axis, independently of the exporter.
        hashes = {}
        time = np.arange(501) * .001
        for name, amplitude in (("estimation.csv", .45), ("validation.csv", -.32)):
            path = self.root / name
            velocity = amplitude / .24 * (1 - np.exp(-.24 / .052 * time))
            rows = np.column_stack((time, velocity, np.full_like(time, amplitude)))
            np.savetxt(path, rows, delimiter=",", comments="",
                       header="time_s,velocity_rad_s,applied_torque_nm")
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        self.model = {"schema": "yaw-axis.zoh.v1", "scope": "synthetic_only", "dt_s": .001,
                      "input": "applied_torque_nm", "output": "velocity_rad_s", "hold": "zoh[k,k+1)",
                      "inertia_kg_m2": .052, "damping_nm_s_rad": .24,
                      "logs_sha256": hashes, "validation_rmse_rad_s": 0.}
        computed = design_lqr(.052, .24, .001)
        self.design = {"schema": "yaw-axis.lqr.v1", "scope": "synthetic_only", "dt_s": .001,
                       "q": [1600., 1.], "r": .2, "feedback": "K@(reference-state)",
                       "torque_limit_nm": 3., "torque_slew_nm_s": 100., "validation_rmse_rad_s": 0.,
                       "spectral_radius": computed["spectral_radius"], **computed["gain"]}
        # A scalar double-precision loop supplies an independent reference for the C test.
        a, b = np.array(computed["ad"]), np.array(computed["bd"])[:, 0]
        state = np.zeros(2)
        last = 0.
        rows = []
        for k, target in enumerate(np.repeat([0., .025, -.025], [1, 400, 400])):
            raw = self.design["k_position"] * (target - state[0]) - self.design["k_velocity"] * state[1]
            last = max(last - .1, min(last + .1, max(-3., min(3., raw))))
            rows.append([.001 * k, state[1], last, state[0], target])
            state = a @ state + b * last
        self.trace = np.array(rows)
        self.save()

    def save(self):
        model = self.root / "model.json"
        model.write_text(json.dumps(self.model))
        trace = self.root / "reference.csv"
        np.savetxt(trace, self.trace, delimiter=",", header=yaw.HEADER, comments="")
        self.design["model_sha256"] = hashlib.sha256(model.read_bytes()).hexdigest()
        self.design["reference_sha256"] = hashlib.sha256(trace.read_bytes()).hexdigest()
        (self.root / "design.json").write_text(json.dumps(self.design))

    def test_c_replay_exercises_both_limiters(self):
        report = yaw.check(self.root, self.root, self.output)
        self.assertEqual(report["samples"], 801)
        self.assertTrue(all(report["limited_samples"].values()))
        self.assertLess(report["max_tail_error_rad"], 1e-4)
        self.assertTrue((self.output / "actual.csv").is_file())
        with self.assertRaises(FileExistsError):
            yaw.check(self.root, self.root, self.output)

    def test_mixed_files_and_changed_gains_rejected_before_replay(self):
        (self.root / "model.json").write_text(json.dumps(self.model, indent=2))
        with self.assertRaisesRegex(ValueError, "model_sha256"):
            yaw.load_case(self.root, self.root)
        self.design["k_velocity"] += .1
        self.save()
        with self.assertRaisesRegex(ValueError, "k_velocity"):
            yaw.load_case(self.root, self.root)

    def test_rehashed_but_wrong_trace_cannot_drive_the_plant(self):
        self.trace[42, 2] += .1
        self.save()
        with self.assertRaisesRegex(ValueError, "applied_torque_nm"):
            yaw.check(self.root, self.root, self.output)
        self.assertFalse(self.output.exists())

    def test_direct_replay_rechecks_logs_after_all_digests_are_updated(self):
        train = np.loadtxt(self.root / "estimation.csv", delimiter=",", skiprows=1)
        almost_same = train.copy()
        almost_same[50, 2] += 1e-12
        quiet = train.copy()
        quiet[:, 1:] = 0.
        quiet[10, 2] = 1e-12
        other_axis = train.copy()
        other_axis[:, 1] *= 1.3
        for name, rows, message in (("validation.csv", almost_same, "repeats"),
                                    ("validation.csv", quiet, "excitation"),
                                    ("estimation.csv", other_axis, "refit")):
            path = self.root / name
            original = path.read_bytes()
            np.savetxt(path, rows, delimiter=",", comments="",
                       header="time_s,velocity_rad_s,applied_torque_nm")
            self.model["logs_sha256"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
            self.save()
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                yaw.load_case(self.root, self.root)
            path.write_bytes(original)
            self.model["logs_sha256"][name] = hashlib.sha256(original).hexdigest()

    def test_matched_but_false_rmse_claims_are_rejected(self):
        self.model["validation_rmse_rad_s"] = self.design["validation_rmse_rad_s"] = .0005
        self.save()
        with self.assertRaisesRegex(ValueError, "RMSE"):
            yaw.load_case(self.root, self.root)

    def test_rehashed_missing_or_shifted_samples_rejected(self):
        self.trace[31, 0] += .001
        self.save()
        with self.assertRaisesRegex(ValueError, "timing"):
            yaw.load_case(self.root, self.root)
        self.trace = self.trace[:20]
        self.save()
        with self.assertRaisesRegex(ValueError, "sample count"):
            yaw.load_case(self.root, self.root)
