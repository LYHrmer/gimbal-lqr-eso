"""Task-based tuning scores and native C reversal."""
import csv
import json
from unittest import TestCase
from unittest.mock import patch

from sim import tune_yaw_tracking as study
from sim.c_core import Config, Core


class TrackingTest(TestCase):
    def setUp(self):
        self.profile = json.loads(study.PROFILE.read_text())
        self.base = self.profile["controller"]

    def test_reference_gain_and_native_reversal(self):
        recreated = study.candidate(self.base, 1600, 1., 80., .8)
        self.assertEqual(bytes(Config(**self.base)), bytes(Config(**recreated)))
        core = Core()
        nominal = study.reversal(core, Config(**self.base), .039, 1, .002, .025)
        self.assertAlmostEqual(nominal["overshoot_pct"], 9.078, places=2)
        self.assertEqual(nominal["settling_ms"], 121.)
        delayed = study.reversal(core, Config(**self.base), .039, 1, .008, .025)
        self.assertIsNone(delayed["settling_ms"])
        self.assertGreater(delayed["overshoot_pct"], nominal["overshoot_pct"])

    def test_published_nominal_comparison(self):
        with (study.ROOT / "results/yaw_tracking.csv").open() as source:
            nominal = {r["controller"]: r for r in csv.DictReader(source) if r["case"] == "nominal"}
        with patch.object(study, "select", side_effect=AssertionError("unexpected grid search")), \
             patch.object(study.YawLoop, "margins", side_effect=AssertionError("unexpected scan")):
            report = study.experiment()
        self.assertEqual(set(report["tests"]), {"nominal"})
        self.assertEqual(set(report["tests"]["nominal"]), set(nominal))
        for name, row in report["tests"]["nominal"].items():
            expected = nominal[name]
            self.assertTrue(row["local"]["stable"])
            self.assertAlmostEqual(row["tracking"]["position_rmse_deg"],
                                   float(expected["position_rmse_deg"]), delta=.0001)
            self.assertEqual(row["reversal"]["settling_ms"], float(expected["reversal_settling_ms"]))
            self.assertAlmostEqual(row["reversal"]["overshoot_pct"], float(expected["reversal_overshoot_pct"]), places=3)
            loop = study.YawLoop(Config(**report["controllers"][name]), study.DT, .002, 1)
            self.assertAlmostEqual(loop.margins()["pm_deg"], float(expected["pm_deg"]), places=3)

    def test_both_tasks_and_loads_contribute(self):
        def result(error, time):
            return dict(local=dict(stable=True, pm_deg=48., gm_up_db=10., ms=1.5),
                        tracking=dict(position_rmse_deg=error), reversal=dict(settling_ms=time))

        base = dict(nominal=result(.02, 100), loaded=result(.04, 80))
        trial = dict(nominal=result(.01, 100), loaded=result(.02, 160))
        self.assertEqual(study.score(trial, base), 1.)
        trial["loaded"]["reversal"]["settling_ms"] = 80
        self.assertEqual(study.score(trial, base), .75)
        trial["nominal"]["local"]["pm_deg"] = 40.
        self.assertIsNone(study.score(trial, base))

    def test_timing_does_not_participate_in_selection(self):
        self.assertFalse(set(study.DEV_SEEDS) & set(study.TEST_SEEDS))
        selected = dict(self.base, eso_gain=1.)
        trials = [dict(config=self.base), dict(config=selected)]
        winners = dict(nominal_focus=1, both_loads=0)
        with patch.object(study, "select", return_value=(trials, winners)), \
             patch.object(study, "measure", return_value={}) as measure, \
             patch.object(study, "load_stress_timing", return_value=(3, 6.)):
            report = study.experiment("fit.json", full=True)
        self.assertEqual(report["selected_indices"], winners)
        self.assertEqual(len(measure.call_args_list), 3*len(report["tests"]))
        for i, call in enumerate(measure.call_args_list):
            self.assertEqual(call.args[2], selected if i % 3 == 1 else self.base)
            self.assertEqual(call.args[3], study.TEST_SEEDS)
        stresses = [call.kwargs["timing"] for call in measure.call_args_list if "timing" in call.kwargs]
        self.assertEqual(stresses, [(3, 6.)]*3)
