"""Synthetic records for the command/readback and Pitch regressions."""
from dataclasses import replace
import json
import unittest
from unittest.mock import patch

import numpy as np

from tools import gimbal_fit
from tools.gimbal_fit import cross_validate_timing, fit_actuator, fit_pitch
from tools.gimbal_log import GimbalLog


def actuator(seed, delay=3, tau_ms=4.5):
    rng = np.random.default_rng(seed)
    dt = rng.uniform(.00085, .00115, 600)
    t = np.r_[0., np.cumsum(dt)]
    raw = rng.normal(size=len(t))
    command = np.clip(raw, -.8, .8)
    y = np.zeros_like(command)
    if tau_ms:
        for i, h in enumerate(dt):
            a = np.exp(-h * 1000. / tau_ms)
            y[i+1] = a*y[i] + (1.-a)*command[max(0, i-delay)]
    else:
        y = command[np.maximum(0, np.arange(len(t))-delay)]
    return GimbalLog(t, command, y, t*0., t*0., command != raw, "yaw", "Nm")


def pitch():
    t = np.arange(6000) * .001
    omega = np.array([1.3, 2.9, 5.7]) * 2 * np.pi
    amplitude = np.array([.085, .055, .015])
    phase = np.outer(omega, t)
    theta = -.13 + amplitude @ np.cos(phase)
    speed = -(amplitude*omega) @ np.sin(phase)
    acceleration = -(amplitude*omega**2) @ np.cos(phase)
    torque = (.018*acceleration + .035*speed + .12*np.tanh(speed/.05)
              + .65*np.cos(theta) - .23*np.sin(theta))
    stage = np.where(t < 2., 2, np.where(t < 4., 3, 4))
    return GimbalLog(t, torque, torque.copy(), theta, speed, np.zeros(len(t), bool),
                     "pitch", "Nm", stage=stage, fb_new=np.ones(len(t), bool))


class ActuatorFitTests(unittest.TestCase):
    def test_cross_validation_freezes_every_delay_profile_and_scans_once(self):
        logs = [actuator(1), actuator(2), actuator(3, delay=3, tau_ms=1.)]
        with patch.object(gimbal_fit, "_lag_grid", wraps=gimbal_fit._lag_grid) as grid:
            report = cross_validate_timing(logs)
        self.assertEqual(grid.call_count, 3)
        self.assertEqual(report["summary"]["ordered_pairs"], 6)
        self.assertEqual([f["validation_indices"] for f in report["folds"]],
                         [[1, 2], [0, 2], [0, 1]])
        self.assertEqual(report["summary"]["by_delay"][3]["tau_ms_by_train"], [4.5, 4.5, 1.])
        errors = []
        for i, fold in enumerate(report["folds"]):
            self.assertEqual(fold["train_index"], i)
            expected = fit_actuator(logs[i], [log for j, log in enumerate(logs) if j != i])
            for model in ("pure_delay", "delay_lag"):
                self.assertEqual(fold[model], expected[model])
            profile = fold["grid"]["best_by_delay"][3]
            self.assertLess(profile["train_rmse"], 1e-12)
            for j, rmse in zip(fold["validation_indices"], profile["validation_rmse"]):
                # The third capture has the same delay but a different lag. Selecting tau
                # on that test capture would incorrectly make all six errors vanish.
                self.assertEqual(rmse > .1, i == 2 or j == 2)
                errors.append(rmse)
        self.assertAlmostEqual(report["summary"]["delay_lag"]["mean_rmse"], np.mean(errors))
        self.assertAlmostEqual(report["summary"]["by_delay"][3]["mean_rmse"], np.mean(errors))
        json.dumps(report, allow_nan=False)

    def test_cross_validation_keeps_lag_model_losses_and_rejects_duplicate_runs(self):
        a, b = actuator(1, 6, 0.), actuator(2, 6, 0.)
        summary = cross_validate_timing([a, b])["summary"]
        self.assertEqual(summary["lag_wins"], 0)
        self.assertEqual(summary["pure_delay"]["max_rmse"], 0.)
        self.assertGreater(summary["delay_lag"]["mean_rmse"], 0.)
        for logs in ([a], [a, b, b], [a, replace(b, unit="A")]):
            with self.assertRaises(ValueError):
                cross_validate_timing(logs)

    def test_exact_zoh_jitter_clamped_commands_and_frozen_validation(self):
        train, validation = actuator(1), actuator(2)
        result = fit_actuator(train, [validation, actuator(3, delay=7, tau_ms=1.)])
        model = result["delay_lag"]
        self.assertEqual((model["delay_samples"], model["tau_ms"]), (3, 4.5))
        self.assertAlmostEqual(model["train"]["r2"], 1.)
        self.assertLess(model["validation"][0]["rmse"], 1e-12)
        self.assertGreater(model["validation"][1]["rmse"], .1)
        self.assertGreater(result["correlation"]["train"]["clipped_samples"], 0)
        self.assertEqual(model["train"]["samples"], result["pure_delay"]["train"]["samples"])
        json.dumps(result, allow_nan=False)

    def test_pure_delay_has_no_extra_sample_and_correlation_uses_positive_lag(self):
        result = fit_actuator(actuator(4, 6, 0.), actuator(5, 6, 0.))
        self.assertEqual(result["pure_delay"]["delay_samples"], 6)
        self.assertEqual(result["pure_delay"]["validation"][0]["rmse"], 0.)
        self.assertEqual(result["correlation"]["train"]["peak_delay_samples"], 6)
        self.assertAlmostEqual(result["correlation"]["train"]["correlation"], 1.)
        self.assertTrue(result["warnings"])

    def test_stale_feedback_excluded_without_removing_input_intervals(self):
        log = actuator(6)
        fresh = np.ones(len(log.t_s), bool)
        fresh[30::2] = False
        held = replace(log, fb_new=fresh, feedback=np.where(fresh, log.feedback, -100.))
        result = fit_actuator(held, actuator(7))
        self.assertLess(result["delay_lag"]["train"]["rmse"], 1e-12)
        self.assertEqual(result["correlation"]["train"]["stale_samples"], int(sum(~fresh)))

    def test_invalid_records_cannot_be_used_as_independent_validation(self):
        log, other = actuator(1), actuator(2)
        for bad in (None, [], log, [other, other], replace(log, t_s=log.t_s*1.001),
                    replace(other, unit="A"), replace(other, axis="pitch"),
                    replace(other, t_s=other.t_s[::-1]), replace(other, feedback=other.t_s*0.),
                    replace(other, command=other.command*np.nan)):
            with self.assertRaises(ValueError):
                fit_actuator(log, bad)
        for kw in (dict(max_delay_samples=-1), dict(max_delay_samples=True),
                   dict(tau_step_ms=0.), dict(max_tau_ms=float("inf"))):
            with self.assertRaises(ValueError):
                fit_actuator(log, other, **kw)


class PitchFitTests(unittest.TestCase):
    def test_external_holdout_does_not_change_fit(self):
        a = replace(pitch(), stage=None)
        other = replace(a, feedback=-a.feedback)
        report = fit_pitch(a, validation_log=other)
        self.assertEqual(report["validation_source"], "external")
        model = report["models"]["no_offset"]
        self.assertEqual(model["coefficients"], fit_pitch(a)["models"]["no_offset"]["coefficients"])
        self.assertLess(model["validation"]["r2"], 0.)
        self.assertTrue(any("failed independent" in w for w in report["warnings"]))
        with self.assertRaises(ValueError):
            fit_pitch(a, validation_log=a)

    def test_absolute_angle_and_narrow_travel_make_offset_unreliable(self):
        x = pitch()
        result = fit_pitch(replace(x, angle_rad=x.angle_rad-.32), angle_offset_rad=.32)
        full, compact = (result["models"][key] for key in ("with_offset", "no_offset"))
        self.assertGreater(full["normalized_condition"], 100.)
        self.assertFalse(full["eligible"])
        self.assertEqual(result["recommendation"], "no_offset")
        self.assertLess(compact["normalized_condition"], 20.)
        for name, truth in (("inertia", .018), ("damping", .035), ("coulomb", .12),
                            ("gravity_cos", .65), ("gravity_sin", -.23)):
            self.assertAlmostEqual(compact["coefficients"][name], truth, delta=.0002)
        self.assertGreater(compact["validation"]["r2"], .99999)
        json.dumps(result, allow_nan=False)

    def test_lag_alignment_does_not_wrap_or_leak_across_validation(self):
        original = pitch()
        for shift in (-12, 12):
            log = replace(original, feedback=np.roll(original.feedback, -shift))
            shifted = fit_pitch(log, torque_shift_samples=shift)
            self.assertGreater(shifted["training_windows"]["excluded_shift"], 0)
            self.assertGreater(shifted["validation_windows"]["excluded_shift"], 0)
            self.assertGreater(shifted["models"]["no_offset"]["validation"]["r2"], .99999)
            self.assertLess(fit_pitch(log)["models"]["no_offset"]["validation"]["r2"], .999)
        altered = replace(original, feedback=np.where(original.stage == 4, 100., original.feedback))
        self.assertEqual(fit_pitch(altered)["models"]["no_offset"]["coefficients"],
                         fit_pitch(original)["models"]["no_offset"]["coefficients"])

    def test_exclusion_includes_window_endpoints_and_preserves_current_units(self):
        x = pitch()
        x.clipped[150] = True
        x.fb_new[250] = False
        result = fit_pitch(replace(x, unit="A", stage=None))
        self.assertEqual(result["training_windows"]["excluded_clipped"], 5)
        self.assertEqual(result["training_windows"]["excluded_stale"], 5)
        self.assertEqual(result["error_unit"], "A*s")
        self.assertIsNone(result["models"]["no_offset"]["validation"])
        self.assertTrue(result["warnings"])

    def test_degenerate_pitch_and_invalid_parameters_are_not_recommended(self):
        x = pitch()
        static = replace(x, angle_rad=x.t_s*0., velocity_rad_s=x.t_s*0.)
        result = fit_pitch(static)
        self.assertIsNone(result["recommendation"])
        self.assertIsNone(result["models"]["with_offset"]["normalized_condition"])
        json.dumps(result, allow_nan=False)
        for bad in (actuator(1), replace(x, clipped=np.ones(len(x.t_s), bool))):
            with self.assertRaises(ValueError):
                fit_pitch(bad)
        for kw in (dict(window_samples=0), dict(stride_samples=-1), dict(vc_rad_s=0.),
                   dict(angle_offset_rad=float("nan")), dict(torque_shift_samples=1.5)):
            with self.assertRaises(ValueError):
                fit_pitch(x, **kw)


if __name__ == "__main__":
    unittest.main()
