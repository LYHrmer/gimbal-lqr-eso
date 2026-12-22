"""Small-signal loop test with the native C controller and an ideal ZOH plant.

Inject d downstream of the controller's command memory, before the delay.
For zero reference the return signal is u = -L (u + d). Measure both sides
of the summing point with the loop closed, using d as the spectral reference.
No hardware, protocol quantization, sensor noise or timestamp jitter is modeled.
"""
import math

import numpy as np
from scipy.signal import cont2discrete

from sim.c_core import Config, Core, Feedback, Reference


TONES_HZ = (5, 10, 13, 15, 18, 20, 30, 40, 60, 80)
TONE_AMPLITUDE_NM = 1e-4
SETTLING_SECONDS = 8
BLOCKS = 4
# Numerical agreement thresholds for noise-free simulation only.
DB_TOLERANCE = 0.01
PHASE_TOLERANCE_DEG = 0.05
MIN_COHERENCE = 0.999
MIN_RESPONSE_RATIO = 1e-6


def _estimate(probe, response):
    """DFT coefficients by block and tone. Coherence checks repeatability only."""
    power = np.sum(abs(probe)**2, axis=0)
    cross = np.sum(probe.conj() * response, axis=0)
    relative = cross / power
    if not np.all(np.isfinite(relative)) or np.any(abs(relative) < MIN_RESPONSE_RATIO):
        raise RuntimeError("Unresolved tone relative to injection, cannot form a loop ratio")
    coherence = abs(cross)**2 / (power * np.sum(abs(response)**2, axis=0))
    return relative, np.minimum(coherence, 1.)


def verify_injection(core: Core, config: Config, dt, lag, delay, inertia_multiplier,
                     loop_at_hz):
    """Check a stable single-axis case against a vectorized complex loop response.

    Invalid inputs and unusable runs raise. A usable but mismatched response
    retains all measurements with passed=False. Each block spans one second.
    """
    if (type(delay) is not int or delay < 0 or
            not all(math.isfinite(x) and x > 0 for x in (dt, lag, inertia_multiplier))):
        raise ValueError("Require nonnegative integer delay and positive finite plant parameters")
    if not config.dt_min_s <= np.float32(dt) <= config.dt_max_s:
        raise ValueError("dt outside controller timing limits")
    rate = round(1 / dt)
    if not math.isclose(rate * dt, 1., rel_tol=1e-12) or rate <= 2 * max(TONES_HZ):
        raise ValueError("Require integer samples per second and all tones below Nyquist")
    tones = np.array(TONES_HZ)
    expected = np.asarray(loop_at_hz(tones.astype(float)), dtype=complex)
    if (expected.shape != tones.shape or not np.all(np.isfinite(abs(expected)))
            or np.any(abs(expected) == 0)):
        raise ValueError("Expected a finite nonzero loop response at every tone")

    controller = core.init(config)
    inertia = config.inertia_kg_m2 * inertia_multiplier
    dynamics = np.array([[0., 1., 0.],
                         [0., -config.damping_nm_s_rad / inertia, 1. / inertia],
                         [0., 0., -1. / lag]])
    drive = np.array([[0.], [0.], [1. / lag]])
    ad, bd, *_ = cont2discrete((dynamics, drive, np.eye(3), np.zeros((3, 1))), dt,
                               method="zoh")
    phase = 2 * np.pi * np.outer(tones, np.arange(rate) * dt)
    block = TONE_AMPLITUDE_NM * np.sin(phase).sum(axis=0)
    probe = np.tile(block, SETTLING_SECONDS + BLOCKS)
    command = np.empty_like(probe)
    drive_input = np.empty_like(probe)
    state = np.zeros(3)
    reference = Reference(0., 0., 0., 0., True)
    for k, d in enumerate(probe):
        feedback = Feedback(state[0], state[1], 0., 0., True, False)
        output = core.step(controller, feedback, reference, dt)
        if output.status != (1 if k == 0 else 0) or output.flags:
            raise RuntimeError(f"Injection hit a guard or limiter at sample {k}, "
                               f"status={output.status}, flags={output.flags}")
        command[k] = output.torque_nm
        # last_torque_nm remains u, while only u+d enters the actuator queue.
        drive_input[k] = output.torque_nm + d
        held = drive_input[k - delay] if k >= delay else 0.
        state = ad @ state + bd[:, 0] * held

    def coefficients(signal):
        blocks = signal[SETTLING_SECONDS * rate:].reshape(BLOCKS, rate)
        return (2. / rate) * np.fft.rfft(blocks, axis=1)[:, tones]

    excitation = coefficients(probe)
    if not np.allclose(abs(excitation), TONE_AMPLITUDE_NM, rtol=1e-9, atol=0.):
        raise RuntimeError("Injection tones do not match requested amplitudes")
    u, cu = _estimate(excitation, coefficients(command))
    v, cv = _estimate(excitation, coefficients(drive_input))
    measured = -u / v
    samples = []
    for hz, actual, model, coherence, denominator in zip(
            tones, measured, expected, np.minimum(cu, cv), abs(v)):
        db = 20 * math.log10(abs(actual))
        model_db = 20 * math.log10(abs(model))
        db_error = db - model_db
        phase_deg = float(np.angle(actual, deg=True))
        model_phase_deg = float(np.angle(model, deg=True))
        phase_error = math.remainder(phase_deg - model_phase_deg, 360.)
        samples.append({
            "frequency_hz": int(hz), "measured_db": db, "expected_db": model_db,
            "measured_phase_deg": phase_deg, "expected_phase_deg": model_phase_deg,
            "db_error": db_error, "phase_error_deg": phase_error,
            "coherence": float(coherence), "drive_to_probe_magnitude": float(denominator),
            "passed": bool(coherence >= MIN_COHERENCE and abs(db_error) <= DB_TOLERANCE
                           and abs(phase_error) <= PHASE_TOLERANCE_DEG),
        })
    return {
        "passed": all(row["passed"] for row in samples),
        "max_abs_db_error": max(abs(row["db_error"]) for row in samples),
        "max_abs_phase_error_deg": max(abs(row["phase_error_deg"]) for row in samples),
        "min_coherence": min(row["coherence"] for row in samples),
        "samples": samples,
        "dt_s": float(dt), "command_delay_samples": delay, "actuator_lag_s": float(lag),
        "inertia_multiplier": float(inertia_multiplier), "tone_amplitude_nm": TONE_AMPLITUDE_NM,
        "settling_s": SETTLING_SECONDS, "one_second_blocks": BLOCKS,
        "peak_abs_command_nm": float(np.max(abs(command))),
        "limiter_or_fault_samples": 0,
        "thresholds": {"absolute_db": DB_TOLERANCE, "absolute_phase_deg": PHASE_TOLERANCE_DEG,
                       "min_coherence": MIN_COHERENCE, "min_response_ratio": MIN_RESPONSE_RATIO},
    }
