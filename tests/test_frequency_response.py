"""Independent checks for the Yaw loop cut, the frequency channels and selection."""
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest

import numpy as np

from sim.analyze_local_dynamics import c_jacobian, spectral_radius
from sim.c_core import Core, Config
from sim.frequency_response import YawLoop, crossings
from sim.optimize_yaw import DEV_SEEDS, PROFILE, controller, rank, screen
from sim.validate_yaw_candidates import SEEDS

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT/"results/yaw_frequency"


class FrequencyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = json.loads(PROFILE.read_text())
        cls.native = Core()

    def setUp(self):
        self.cfg = Config(**self.profile["controller"])

    def model(self, delay=1, inertia=1.):
        return YawLoop(self.cfg, .001, .002, delay, inertia)

    def test_pure_state_feedback_and_integer_delay(self):
        self.cfg.k_integral = self.cfg.eso_gain = 0.
        model = self.model()
        ad, bd = model.physical
        gain = np.array([self.cfg.k_position, self.cfg.k_velocity, 0.])
        f = np.array([.2, 2., 13., 40., 150., 500.])
        z = np.exp(2j*np.pi*.001*f)
        independent = np.array([gain @ np.linalg.solve(zi*np.eye(3)-ad, bd) for zi in z])
        for d in (0, 1, 5, 10):
            np.testing.assert_allclose(self.model(d).loop(f), independent/z**d, rtol=1e-10)
        self.assertAlmostEqual(model.margins()["pm_deg"], 60.216, places=3)

    def test_grid_hits_and_both_directions(self):
        f = np.arange(1., 6.)
        y = lambda x: (x-1.5)*(x-3)*(x-4.5)
        np.testing.assert_allclose(crossings(f, y(f), y), [1.5, 3., 4.5])
        for hz in (0., -1., 501., np.nan):
            with self.assertRaises(ValueError):
                self.model().loop(hz)

    def test_margin_is_nearest_boundary_not_first_crossing(self):
        model = self.model(5)
        m = model.margins()
        self.assertEqual(len(m["negative_real_crossings"]), 5)
        self.assertAlmostEqual(m["gm_down_db"], -23.0343, places=3)
        self.assertAlmostEqual(m["gm_up_db"], 8.2944, places=3)
        for gm in (m["gm_up_db"], m["gm_down_db"]):
            for multiple in (.999, 1.001):
                a = model.opened + model.feedback * 10**(gm*multiple/20)
                self.assertEqual(spectral_radius(a) < 1, multiple < 1)
        self.assertAlmostEqual(m["extra_delay_ms"] + 4, self.model().margins()["extra_delay_ms"])

    def test_unstable_case_cannot_report_usable_margins(self):
        model = self.model(10, .75)
        m = model.margins()
        self.assertGreater(m["spectral_radius"], 1.)
        for key in ("pm_deg", "gm_up_db", "extra_delay_ms", "ms", "mt"):
            self.assertIsNone(m[key])
        self.assertIsNone(model.channel_metrics())

    def test_c_input_map_and_current_command_timing(self):
        self.cfg.velocity_error_filter_tau_s = .002
        model = self.model(5)
        jac = c_jacobian(self.native, self.cfg, .001, model.physical, 5, 1e-5, include_inputs=True)
        n = len(jac)
        np.testing.assert_allclose(jac, np.c_[model.closed, model.inputs], atol=5e-5)
        f = 18.
        jw = 2j*math.pi*f
        # Evaluate output as feedthrough plus previous state, independently of z*X.
        x = np.linalg.solve(np.exp(jw*.001)*np.eye(n)-jac[:, :n], jac[:, n:])
        u = jac[-1, :n] @ x + jac[-1, n:]
        expected = (x[0, :3] @ [1., jw, jw*jw], u[3], u[4])
        np.testing.assert_allclose(model.channels(f), expected, rtol=2e-5)
        m = model.channel_metrics()
        bw = m["tracking_bandwidth_hz"]
        self.assertAlmostEqual(20*math.log10(abs(model.channels(bw)[0])), -3., places=6)
        self.assertNotAlmostEqual(bw, model.margins()["gain_crossings"][0]["hz"])

    def test_frozen_design_and_c_header(self):
        report = json.loads((REPORTS/"selection.json").read_text())
        self.assertTrue(report["selection_passed"])
        self.assertTrue(set(DEV_SEEDS).isdisjoint(SEEDS))
        self.assertEqual(list(DEV_SEEDS), report["development_seeds"])
        actual = report["candidates"]["selected"]
        design = controller(self.profile, report["selected_design"])
        self.assertTrue(screen(self.profile, design)["qualified"])
        for name, value in design.items():
            self.assertAlmostEqual(actual[name], value, places=6)
        lines = ['#include "yaw_delay_simulation_config.h"', '#include <stdio.h>',
                 'int main(void) { YawConfig c = gm6020_yaw_delay_simulation_config();']
        lines.extend(f'printf("%a\\n", (double)c.{key});' for key, _ in Config._fields_)
        lines.append('return 0; }')
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder)/"probe"
            subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-I",
                            str(ROOT/"include"), "-I", str(ROOT/"variants/gm6020"),
                            "-o", str(exe), "-xc", "-"], input="\n".join(lines), text=True, check=True)
            values = subprocess.check_output([str(exe)], text=True).splitlines()
        config = Config(**actual)
        self.assertEqual([float.fromhex(x) for x in values], [getattr(config,k) for k,_ in Config._fields_])
        self.native.init(config)

    def test_development_rejects_primary_regression(self):
        r = json.loads((REPORTS/"selection.json").read_text())
        base = r["baseline_development"]
        trials = {key: dict(row) for key, row in base.items()}
        trials["primary"]["position_rmse_deg"] = [x*1.06 for x in base["primary"]["position_rmse_deg"]]
        self.assertFalse(rank(trials, base)["eligible"])
        eligible = [x for x in r["experiments"] if x.get("rank", {}).get("eligible")]
        self.assertEqual(r["selected_design"], min(eligible, key=lambda x: x["rank"]["score"])["design"])


    def test_mixed_selection_and_false_success_flags_cannot_pass(self):
        from sim.analyze_local_dynamics import sha256
        from tools.check_yaw_design import check
        selection, frequency, validation = [json.loads((REPORTS/(name+".json")).read_text())
                                            for name in ("selection", "frequency", "validation")]
        digest = sha256(REPORTS/"selection.json")
        with self.assertRaisesRegex(ValueError, "selection"):
            check(selection, "not-the-selection", frequency, validation)
        selected = next(r for r in frequency["cases"] if r["variant"] == "selected")
        selected["injection"]["samples"][0]["measured_phase_deg"] += 10
        with self.assertRaisesRegex(ValueError, "injected response"):
            check(selection, digest, frequency, validation)
        selected["margins"]["pm_deg"] = 90
        with self.assertRaisesRegex(ValueError, "inconsistent pm_deg"):
            check(selection, digest, frequency, validation)
