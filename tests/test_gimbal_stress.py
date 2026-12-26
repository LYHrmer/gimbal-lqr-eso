"""Independent frequency response, CLI screening and mechanical stress regressions."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

from sim.c_core import Config, Core
from sim.frequency_response import YawLoop
from sim.run_gimbal_stress import run_case, transmitted
from tools.actuator_timing import load_stress_timing
from tools.gimbal_fit import fit_actuator
from tools.gimbal_log import GimbalLog
from tools.tune_lqr import design_lqr, timing_check, timing_loop

ROOT = Path(__file__).resolve().parents[1]
CLI = [sys.executable, "-B"] + (["-s"] if sys.flags.no_user_site else []) + [str(ROOT/"tools/tune_lqr.py")]


class TimingTests(unittest.TestCase):
    @staticmethod
    def timing_report(train_dt=.001, validation_dt=.001, tau_ms=7.5):
        def capture(seed, dt):
            t = np.arange(200) * dt
            command = np.random.default_rng(seed).normal(size=len(t))
            y = np.zeros_like(t)
            for k in range(len(t)-1):
                y[k+1] = y[k] + (1-np.exp(-1000*dt/tau_ms))*(command[max(k-1, 0)]-y[k])
            return GimbalLog(t, command, y, t*0., t*0., np.zeros_like(t, bool), "yaw", "Nm")

        def quality(digit, dt):
            return dict(axis="yaw", unit="Nm", samples=200, dt_mean_s=dt,
                        signal_sha256=digit*64, sha256=digit*64)

        return dict(schema="gimbal.offline.v1", input=quality("a", train_dt),
                    validation=quality("b", validation_dt),
                    actuator=fit_actuator(capture(1, train_dt), capture(2, validation_dt)))

    def test_timing_report_cannot_reuse_scores_for_a_different_grid_point(self):
        report = self.timing_report()
        fit = report["actuator"]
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

    def test_design_matches_original_scipy_zoh_and_gain(self):
        for j, damping, dt in ((.039, .3, .001), (.052, .24, .0005), (.039, 0., .002)):
            a = np.array([[0., 1.], [0., -damping/j]])
            b = np.array([[0.], [1./j]])
            ad, bd, *_ = cont2discrete((a, b, np.eye(2), np.zeros((2, 1))), dt, method="zoh")
            q, r = np.diag([1600., 1.]), np.array([[.2]])
            p = solve_discrete_are(ad, bd, q, r)
            k = np.linalg.solve(r + bd.T @ p @ bd, bd.T @ p @ ad)
            design = design_lqr(j, damping, dt)
            np.testing.assert_allclose(design["ad"], ad, rtol=1e-13)
            np.testing.assert_allclose(design["bd"], bd, rtol=1e-13)
            np.testing.assert_allclose([design["gain"]["k_position"], design["gain"]["k_velocity"]],
                                       k[0], rtol=1e-12)
            self.assertAlmostEqual(design["spectral_radius"], max(abs(np.linalg.eigvals(ad-bd@k))))

    def cli(self, dest, *args, code=0):
        cmd = [*CLI, "--output", str(dest), *args]
        run = subprocess.run(cmd, cwd=dest.parent, text=True, capture_output=True)
        self.assertEqual(run.returncode, code, run.stderr)
        return json.loads(dest.read_text()), run

    def assert_margins_close(self, actual, expected):
        self.assertEqual(actual["stable"], expected["stable"])
        for key in ("spectral_radius", "pm_deg", "gm_up_db", "ms"):
            self.assertAlmostEqual(actual[key], expected[key], places=8)

    def test_cli_optional_frequency_sweep_preserves_design(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp)/"design.json"
            plain, run = self.cli(dest)
            expected = design_lqr()
            self.assertEqual(plain["dependencies"], expected["dependencies"])
            self.assertNotIn("timing_check", plain)
            self.assertNotIn("timing_check", run.stdout)
            ideal, _ = self.cli(dest, "--margins")
            for design in (plain, ideal):
                for key in ("k_position", "k_velocity"):
                    self.assertAlmostEqual(design["gain"][key], expected["gain"][key], places=8)
                self.assertAlmostEqual(design["spectral_radius"], expected["spectral_radius"], places=10)
            self.assertEqual(ideal["timing_check"]["source"], "ideal")
            self.assert_margins_close(ideal["timing_check"]["margins"], timing_check(expected, 0, 0.)["margins"])
            manual, _ = self.cli(dest, "--command-delay-samples", "0")
            self.assertEqual(manual["timing_check"]["source"], "manual")
            custom, _ = self.cli(dest, "--min-pm-deg", "80")
            self.assertIn("phase_margin_low_or_unknown", custom["timing_check"]["warnings"])

    def test_period_warning_preserves_queue_count_and_blocks_strict_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, dest = Path(tmp)/"fit.json", Path(tmp)/"design.json"
            path.write_text(json.dumps(self.timing_report(train_dt=.0012, tau_ms=2.)))
            with self.assertRaises(ValueError):
                load_stress_timing(path, .001)
            for args, code in (([], 0), (["--require-margins"], 1)):
                report, run = self.cli(dest, "--timing-report", str(path), *args, code=code)
                check = report["timing_check"]
                self.assertEqual((check["delay_samples"], check["tau_ms"]), (1, 2.))
                self.assert_margins_close(check["margins"], timing_check(design_lqr(), 1, 2.)["margins"])
                self.assertFalse(check["passed"])
                self.assertEqual(check["warnings"], ["timing_period_mismatch"])
                diag = check["timing_report"]
                self.assertTrue(diag["period_mismatch"])
                self.assertIn(diag["warning"], run.stderr)
                self.assertAlmostEqual(diag["train_delay_ms"], 1.2)
                self.assertAlmostEqual(diag["validation_delay_ms"], 1.)
                self.assertAlmostEqual(diag["design_delay_ms"], 1.)

    def test_period_diagnostics_keep_validation_and_reject_invalid_clocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"fit.json"
            report = self.timing_report(validation_dt=.00101, tau_ms=2.)
            path.write_text(json.dumps(report))
            design, _ = self.cli(Path(tmp)/"design.json", "--timing-report", str(path),
                                 "--require-margins")
            self.assertTrue(design["timing_check"]["passed"])
            self.assertFalse(design["timing_check"]["timing_report"]["period_mismatch"])
            report["validation"]["dt_mean_s"] = .001011
            path.write_text(json.dumps(report))
            diag = {}
            self.assertEqual(load_stress_timing(path, .001, diagnostics=diag), (1, 2.))
            self.assertTrue(diag["period_mismatch"])
            for invalid in (0., -1., None, True, float("nan"), float("inf")):
                report["validation"]["dt_mean_s"] = invalid
                path.write_text(json.dumps(report))
                with self.assertRaises(ValueError):
                    load_stress_timing(path, .001, diagnostics={})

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
            cmd = [*CLI, "--require-margins", "--output", str(dest)]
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
