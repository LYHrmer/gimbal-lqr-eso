"""Check the C multisine experiment against a closed-loop state-space model."""
import json
from pathlib import Path
import unittest

import numpy as np

from sim.analyze_local_dynamics import PREFIX, analytic_matrix, physical_zoh
from sim.c_core import Config, Core
from sim.verify_frequency_response import _estimate, verify_injection

ROOT = Path(__file__).resolve().parents[1]


class FrequencyInjectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.core = Core()
        cls.profile = json.loads((ROOT / "profiles/gm6020_current.json").read_text())

    def setUp(self):
        self.config = Config(**self.profile["controller"])
        self.dt = self.profile["dt_s"]
        self.lag = self.profile["actuator_dynamic_assumptions"]["torque_lag_s"]

    def model(self, delay, multiplier=1.):
        plant = physical_zoh(self.config.inertia_kg_m2 * multiplier,
                             self.config.damping_nm_s_rad, self.lag, self.dt)
        closed = analytic_matrix(self.config, self.dt, plant, delay)
        # Compute U/D through the closed recurrence, without opening the loop.
        b = np.zeros(len(closed))
        if delay:
            b[-1] = 1.
        else:
            b[:3] = plant[1]
        c = closed[PREFIX.index("last_torque_nm")]

        def loop(hz):
            z = np.exp(2j * np.pi * hz * self.dt)
            u = np.array([c @ np.linalg.solve(zi * np.eye(len(closed)) - closed, b)
                          for zi in z])
            return -u / (1 + u)

        return loop

    def test_multisine_covers_immediate_and_queued_drive_with_active_eso(self):
        for delay, multiplier in ((0, 1.), (5, .75), (10, 1.)):
            with self.subTest(delay=delay, multiplier=multiplier):
                result = verify_injection(self.core, self.config, self.dt, self.lag,
                                          delay, multiplier, self.model(delay, multiplier))
                self.assertTrue(result["passed"])
                self.assertLess(result["max_abs_db_error"], .001)
                self.assertLess(result["max_abs_phase_error_deg"], .001)
                self.assertGreater(result["min_coherence"], .9999)
                self.assertEqual(result["limiter_or_fault_samples"], 0)
                self.assertEqual([r["frequency_hz"] for r in result["samples"]],
                                 [5, 10, 13, 15, 18, 20, 30, 40, 60, 80])
                json.dumps(result, allow_nan=False)

    def test_gain_and_missing_delay_are_detected_even_with_coherent_data(self):
        model = self.model(0)
        result = verify_injection(self.core, self.config, self.dt, self.lag, 1, 1.,
                                  lambda hz: 2 * model(hz))
        self.assertFalse(result["passed"])
        self.assertGreater(result["min_coherence"], .9999)
        self.assertAlmostEqual(result["max_abs_db_error"], 20 * np.log10(2.), delta=.001)
        self.assertAlmostEqual(result["max_abs_phase_error_deg"], 360 * 80 * self.dt, delta=.001)

    def test_limiter_during_settling_invalidates_the_run(self):
        self.config.torque_limit_nm = 1e-9
        with self.assertRaisesRegex(RuntimeError, "limiter"):
            verify_injection(self.core, self.config, self.dt, self.lag, 1, 1., self.model(1))

    def test_bad_timing_or_model_cannot_pass(self):
        for dt, delay in ((.0011, 1), (.0001, 1), (.001, -1), (.001, .5)):
            with self.subTest(dt=dt, delay=delay), self.assertRaises(ValueError):
                verify_injection(self.core, self.config, dt, self.lag, delay, 1., self.model(1))
        for model in (lambda hz: 1., lambda hz: hz * np.nan, lambda hz: hz * 0.):
            with self.assertRaisesRegex(ValueError, "loop response"):
                verify_injection(self.core, self.config, self.dt, self.lag, 1, 1., model)

    def test_cross_spectrum_checks_repetition_and_rejects_vanishing_denominator(self):
        d = np.ones((4, 1), dtype=complex)
        _, coherence = _estimate(d, np.array([[1.], [1.], [-1.], [1.]]))
        self.assertAlmostEqual(coherence.item(), .25)
        with self.assertRaisesRegex(RuntimeError, "Unresolved"):
            _estimate(d, 1e-12 * d)


if __name__ == "__main__":
    unittest.main()
