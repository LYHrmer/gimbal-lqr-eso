"""Integrity and predeclared acceptance of the GM6020 Yaw holdout experiment."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from sim import validate_yaw_candidates as yaw


def fixture():
    profile = json.loads(yaw.PROFILE.read_text())
    baseline = profile["controller"]
    return profile, {"metadata": {}, "candidates": {
        "baseline": baseline.copy(),
        "half_gain": dict(baseline, eso_gain=.4),
        "selected": dict(baseline, eso_gain=.6, eso_bandwidth_rad_s=60.),
    }}


def metric(error=.1):
    return dict(completed=True, failure=None, first_latched_fault=None, fault_sample_count=0,
                evaluation_start_s=2., evaluation_end_s=6., actual_last_sample_s=6.,
                position_rmse_deg=error, position_max_abs_error_deg=.2, command_rms_nm=.5,
                controller_slew_limit_fraction=.2, controller_hard_limit_fraction=0.,
                command_at_limit_fraction=0., envelope_limited_interval_fraction=0.)


def matrix():
    return {name: {"trials": [
        {"seed": seed, "variants": {"baseline": metric(), "half_gain": metric(), "selected": metric(.09)}}
        for seed in yaw.SEEDS]} for name in yaw.CASES}


class CandidateExecutionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.core = yaw.Core()

    def test_frozen_comparators_and_valid_shared_controllers(self):
        profile, selection = fixture()
        for label in yaw.LABELS:
            variant = deepcopy(selection)
            variant["candidates"]["selected"] = selection["candidates"][label]
            checked = yaw.load_candidates(variant, profile, self.core)
            self.assertEqual(checked["selected"], checked[label])
        for label, key, value in (
            ("baseline", "k_position", 90.), ("half_gain", "eso_gain", .8),
            ("half_gain", "k_integral", 0.), ("selected", "torque_limit_nm", 7.),
            ("selected", "k_position", 0.), ("selected", "eso_gain", True),
            ("selected", "k_velocity", float("nan")), ("selected", "k_integral", 1e39),
            ("selected", "k_integral", "20"), ("selected", "unexpected", 0.),
        ):
            variant = deepcopy(selection)
            variant["candidates"][label][key] = value
            with self.subTest(label=label, key=key, value=value), self.assertRaises(ValueError):
                yaw.load_candidates(variant, profile, self.core)
        for key in ("half_gain", "selected"):
            variant = deepcopy(selection)
            del variant["candidates"][key]
            with self.assertRaises(ValueError):
                yaw.load_candidates(variant, profile, self.core)
        del selection["candidates"]["selected"]["velocity_error_filter_tau_s"]
        with self.assertRaises(ValueError):
            yaw.load_candidates(selection, profile, self.core)
        with self.assertRaises(ValueError):
            json.loads('{"selected": {}, "selected": {}}', object_pairs_hook=yaw.unique_keys)

    def test_real_c_codec_and_held_feedback_outside_holdout(self):
        profile, selection = fixture()
        configs = yaw.load_candidates(selection, profile, self.core)
        scenario, period = yaw.scenario_for(profile, "inertia_075_command_10ms")
        self.assertEqual(period, 1)
        self.assertEqual(scenario.plant.command_delay_samples, 10)
        self.assertAlmostEqual(scenario.plant.inertia_kg_m2, .039 * .75)
        self.assertNotIn(7123, yaw.SEEDS)
        result = yaw.run_candidate(self.core, profile, configs["selected"], 7123, "feedback_500hz")
        self.assertTrue(yaw.valid_result(result), result)
        self.assertEqual(result["actual_c_config"], configs["selected"])
        self.assertEqual(result["feedback_timing"]["max_age_s"], .001)
        self.assertEqual(result["wire_codec"]["kind"], "gm6020_current_v1_4")
        self.assertGreater(result["command_quantization_max_abs_nm"], 0.)

    def test_failed_trial_retained_and_denied_performance_pass(self):
        _, selection = fixture()
        with tempfile.TemporaryDirectory() as tmp, patch.object(yaw, "run_trial", side_effect=RuntimeError("codec failure")):
            path = Path(tmp) / "selection.json"
            path.write_text(json.dumps(selection))
            report = yaw.analyze(path)
        self.assertFalse(report["experiment_valid"])
        self.assertFalse(report["acceptance"]["selected"]["passed"])
        self.assertEqual(len(report["cases"]), 5)
        for case in report["cases"].values():
            self.assertEqual(len(case["trials"]), 5)
            for row in case["trials"]:
                self.assertIsNone(row["rmse_change_percent"]["selected"])
                self.assertEqual(row["variants"]["selected"]["failure"], "codec failure")
        json.dumps(report, allow_nan=False)


class CandidateAcceptanceTests(unittest.TestCase):
    def test_paired_percentages_and_regression_retention(self):
        cases = matrix()
        first = cases["primary"]["trials"][0]
        first["variants"]["baseline"]["position_rmse_deg"] = .08
        valid, acceptance = yaw.assess(cases, unchanged=True)
        self.assertTrue(valid)
        self.assertTrue(acceptance["selected"]["passed"])
        self.assertFalse(acceptance["half_gain"]["passed"])
        stats = cases["primary"]["summary"]["selected"]
        self.assertAlmostEqual(first["rmse_change_percent"]["selected"], 12.5)
        self.assertAlmostEqual(stats["mean_paired_rmse_change_percent"], (12.5 - 4*10) / 5)
        self.assertEqual(stats["regressed_seeds"], [yaw.SEEDS[0]])
        self.assertEqual(stats["improved_pair_count"], 4)

    def test_fault_nonfinite_and_incomplete_samples_invalidate_the_experiment(self):
        for key, value in (("completed", False), ("actual_last_sample_s", 5.99),
                           ("fault_sample_count", 1), ("first_latched_fault", {"status": 4}),
                           ("position_rmse_deg", float("nan")), ("command_rms_nm", float("inf")),
                           ("controller_slew_limit_fraction", 1.1)):
            cases = matrix()
            row = cases["command_10ms"]["trials"][0]
            row["variants"]["selected"][key] = value
            with self.subTest(key=key):
                valid, acceptance = yaw.assess(cases, True)
                self.assertFalse(valid)
                self.assertFalse(acceptance["selected"]["passed"])
                self.assertIsNone(row["rmse_change_percent"]["selected"])
        self.assertFalse(yaw.assess(matrix(), unchanged=False)[0])

    def test_missing_seed_case_or_comparator_is_rejected(self):
        for mode in ("duplicate", "missing", "variant", "case"):
            cases = matrix()
            rows = cases["feedback_500hz"]["trials"]
            if mode == "duplicate":
                rows[1]["seed"] = rows[0]["seed"]
            elif mode == "missing":
                rows.pop()
            elif mode == "variant":
                del rows[1]["variants"]["half_gain"]
            else:
                del cases["feedback_500hz"]
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                yaw.assess(cases, True)

    def test_primary_quality_and_cost_limits(self):
        for key, value in (("position_rmse_deg", .106), ("position_max_abs_error_deg", .211),
                           ("command_rms_nm", .526), *((k, .001) for k in yaw.SATURATION)):
            cases = matrix()
            for row in cases["primary"]["trials"]:
                row["variants"]["selected"][key] = value
            with self.subTest(key=key):
                valid, acceptance = yaw.assess(cases, True)
                self.assertTrue(valid)
                self.assertFalse(acceptance["selected"]["passed"])

    def test_stress_breadth_and_regression_cap(self):
        cases = matrix()
        for case in ("feedback_500hz", "command_5ms"):
            # Three large improvements cannot substitute for four paired wins.
            for row in cases[case]["trials"][:2]:
                row["variants"]["selected"] = metric(.101)
        self.assertTrue(yaw.assess(cases, True)[1]["selected"]["passed"])
        for row in cases["feedback_500hz"]["trials"]:
            row["variants"]["selected"] = metric(.111)
        verdict = yaw.assess(cases, True)[1]["selected"]
        self.assertEqual(verdict["excessive_stress_regressions"], ["feedback_500hz"])
        self.assertFalse(verdict["passed"])
        for row in cases["feedback_500hz"]["trials"]:
            row["variants"]["selected"] = metric(.1)
        for row in cases["command_10ms"]["trials"]:
            row["variants"]["selected"] = metric(.096)
        verdict = yaw.assess(cases, True)[1]["selected"]
        self.assertEqual(verdict["improved_stress_cases"], ["inertia_075_command_10ms"])
        self.assertFalse(verdict["passed"])


if __name__ == "__main__":
    unittest.main()
