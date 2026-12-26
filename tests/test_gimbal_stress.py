"""Independent frequency response, CLI screening and mechanical stress regressions."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
from scipy.signal import cont2discrete

from sim.c_core import Config, Core
from sim.frequency_response import YawLoop
from sim.run_gimbal_stress import run_case, transmitted
from tools.actuator_timing import load_stress_timing
from tools.gimbal_fit import fit_actuator
from tools.gimbal_log import GimbalLog
from tools.tune_lqr import design_lqr, timing_check, timing_loop

ROOT = Path(__file__).resolve().parents[1]


class TimingTests(unittest.TestCase):
    def test_timing_report_cannot_reuse_scores_for_a_different_grid_point(self):
        def capture(seed):
            t = np.arange(200) * .001
            command = np.random.default_rng(seed).normal(size=len(t))
            y = np.zeros_like(t)
            for k in range(len(t)-1):
                y[k+1] = y[k] + (1-np.exp(-1/7.5))*(command[max(k-1, 0)]-y[k])
            return GimbalLog(t, command, y, t*0., t*0., np.zeros_like(t, bool), "yaw", "Nm")

        def quality(digit):
            return dict(axis="yaw", unit="Nm", samples=200, dt_mean_s=.001,
                        signal_sha256=digit*64, sha256=digit*64)

        fit = fit_actuator(capture(1), capture(2))
        report = dict(schema="gimbal.offline.v1", input=quality("a"),
                      validation=quality("b"), actuator=fit)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"fit.json"
            path.write_text(json.dumps(report))
            self.assertEqual(load_stress_timing(path, .001), (1, 7.5))
            # A faster actuator would pass screening, but was never validated.
            fit["delay_lag"]["tau_ms"] = 2.
            path.write_text(json.dumps(report))
            with self.assertRaises(ValueError):
                load_stress_timing(path, .001)
            fit["delay_lag"]["tau_ms"] = 7.5
            fit["delay_lag"]["validation"][0]["rmse"] += .1
            path.write_text(json.dumps(report))
            with self.assertRaises(ValueError):
                load_stress_timing(path, .001)

    def test_open_loop_delay_matches_direct_frequency_shift(self):
        for damping in (0., .30):
            d = design_lqr(damping=damping)
            j, dt = d["parameters"]["inertia"], d["parameters"]["dt"]
            z = np.exp(2j*np.pi*dt*np.array([.5, 3., 10., 15., 70., 200., 490.]))
            for lag in (0., .0075):
                a = [[0., 1.], [0., -damping/j]]
                b = [[0.], [1./j]]
                if lag:
                    a = [[0., 1., 0.], [0., -damping/j, 1./j], [0., 0., -1./lag]]
                    b = [[0.], [0.], [1./lag]]
                plant = (np.array(a), np.array(b), np.eye(len(b)), np.zeros((len(b), 1)))
                ad, bd, *_ = cont2discrete(plant, dt)
                k = np.array([d["gain"]["k_position"], d["gain"]["k_velocity"]])
                g = np.array([k @ np.linalg.solve(x*np.eye(len(b))-ad, bd)[:2,0] for x in z])
                for delay in (0, 1, 6):
                    m = timing_loop(d, delay, 1000*lag)
                    np.testing.assert_allclose(m.loop(np.angle(z)/(2*np.pi*dt)), g/z**delay, rtol=1e-9)

    def test_ideal_slow_and_unstable(self):
        d = design_lqr()
        self.assertAlmostEqual(timing_loop(d, 0, 0.).rho, d["spectral_radius"])
        self.assertTrue(timing_check(d, 1, 2.)["passed"])
        slow = timing_check(d, 1, 7.5)
        self.assertFalse(slow["passed"])
        self.assertAlmostEqual(slow["margins"]["pm_deg"], 40.0055, places=3)
        bad = timing_check(d, 12, 7.5)
        self.assertFalse(bad["passed"])
        self.assertIsNone(bad["margins"]["pm_deg"])
        for delay, lag in ((1., 0), (-1, 1), (2, -1.), (2, float("nan"))):
            with self.assertRaises(ValueError):
                timing_check(d, delay, lag)

    def test_strict_exit_retains_diagnostics(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp)/"out.json"
            cmd = [sys.executable, "-B", str(ROOT/"tools/tune_lqr.py"),
                   "--require-margins", "--output", str(dest)]
            self.assertEqual(subprocess.run(cmd, cwd=tmp, capture_output=True).returncode, 2)
            self.assertFalse(dest.exists())
            run = subprocess.run(cmd+["--command-delay-samples", "12", "--torque-lag-ms", "7.5"],
                                 cwd=tmp, capture_output=True)
            self.assertEqual(run.returncode, 1)
            report = json.loads(dest.read_text())
            self.assertLess(report["spectral_radius"], 1.)
            self.assertFalse(report["timing_check"]["margins"]["stable"])


class ComplianceTests(unittest.TestCase):
    def test_rigid_native_tracking_matches_closed_loop_channels(self):
        cfg = Config(**json.loads((ROOT/"profiles/dm4310_24v.json").read_text())["controller"])
        core = Core()
        for delay, tau_ms in ((0, .5), (1, 2.), (1, 8.)):
            trial = run_case(core, cfg, .001, delay, tau_ms)
            self.assertEqual(trial["torque_limited_samples"] + trial["slew_limited_samples"], 0)
            loop = YawLoop(cfg, .001, tau_ms/1000, delay)
            tracking = loop.channels(2.)[0]
            self.assertAlmostEqual(trial["rmse_deg"], 5*abs(1-tracking)/np.sqrt(2), delta=2e-6)

    def test_clearance_and_reversal(self):
        for sign in (-1, 1):
            self.assertEqual(transmitted(.005*sign, 2., 100., 1., .01), 0.)
            self.assertAlmostEqual(transmitted(.02*sign, .5*sign, 100., 1., .01), 1.5*sign)
            self.assertEqual(transmitted(.02*sign, -2.*sign, 100., 1., .01), 0.)
        self.assertEqual(transmitted(0., -.5, 100., 1., 0.), -.5)

    def test_contact_integration_convergence(self):
        cfg = Config(**json.loads((ROOT/"profiles/dm4310_24v.json").read_text())["controller"])
        core = Core()
        coarse, fine = [run_case(core, cfg, .001, 1, 8., mode_hz=45., gap_deg=.3,
                                 vibration=.02, substeps=n) for n in (4, 8)]
        self.assertGreater(coarse["peak_twist_deg"], .15)
        for key in ("rmse_deg", "command_rms_nm", "increment_rms_nm"):
            self.assertLess(abs(coarse[key]/fine[key]-1.), .01)


if __name__ == "__main__":
    unittest.main()
