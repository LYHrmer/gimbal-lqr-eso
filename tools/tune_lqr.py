#!/usr/bin/env python3
"""Discrete ZOH LQR design for torque -> [position, velocity]."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import scipy
from scipy.linalg import expm, solve_discrete_are

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))


def design_lqr(inertia=0.039, damping=0.30, dt=0.001,
               q_position=1600.0, q_velocity=1.0, r_torque=0.2):
    values = dict(inertia=inertia, damping=damping, dt=dt,
                  q_position=q_position, q_velocity=q_velocity, r_torque=r_torque)
    for name, value in values.items():
        if name == "damping":
            if not math.isfinite(value) or value < 0:
                raise ValueError("damping must be finite and nonnegative")
            continue
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    # The last coordinate holds torque constant over one sample (exact ZOH).
    zoh = expm(dt * np.array([[0., 1., 0.], [0., -damping / inertia, 1. / inertia],
                              [0., 0., 0.]]))
    a, b = zoh[:2, :2], zoh[:2, 2:]
    q = np.diag([q_position, q_velocity])
    r = np.array([[r_torque]])
    p = solve_discrete_are(a, b, q, r)
    gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
    poles = np.linalg.eigvals(a - b @ gain)
    radius = float(np.max(np.abs(poles)))
    if not np.all(np.isfinite(gain)) or not math.isfinite(radius) or radius >= 1.0:
        raise ValueError("design is non-finite or closed-loop spectral radius >= 1")
    residual = a.T @ p @ a - p - a.T @ p @ b @ gain + q
    return {
        "model": "J * acceleration + B * velocity = torque; exact ZOH",
        "feedback_convention": "torque = K @ (reference_state - measured_state)",
        "parameters": values,
        "state_units": ["rad", "rad/s"], "input_units": "N.m",
        "ad": a.tolist(), "bd": b.tolist(), "q": q.tolist(), "r": r.tolist(),
        "gain": {"k_position": float(gain[0, 0]), "k_velocity": float(gain[0, 1])},
        "closed_loop_poles": [{"real": float(p.real), "imag": float(p.imag)} for p in poles],
        "spectral_radius": radius,
        "dare_residual_max_abs": float(np.max(np.abs(residual))),
        "dependencies": {"numpy": np.__version__, "scipy": scipy.__version__},
        "scope": "nominal linear unsaturated model; not a hardware stability certificate",
    }


def timing_loop(design, delay_samples, tau_ms):
    """Close the unmodified state feedback around a queued, optionally lagged ZOH plant."""
    from sim.analyze_local_dynamics import physical_zoh
    from sim.frequency_response import ReturnRatio

    if type(delay_samples) is not int or not 0 <= delay_samples <= 64:
        raise ValueError("command delay must be an integer from 0 to 64 samples")
    if type(tau_ms) not in (int, float) or not math.isfinite(tau_ms) or tau_ms < 0:
        raise ValueError("torque lag must be finite and nonnegative")
    p = design["parameters"]
    if tau_ms:
        a, b = physical_zoh(p["inertia"], p["damping"], tau_ms / 1000., p["dt"])
    else:
        a, b = np.array(design["ad"]), np.array(design["bd"])[:, 0]
    n = len(a)
    size = n + delay_samples
    opened = np.zeros((size, size))
    opened[:n, :n] = a
    command = np.zeros(size)
    command[:2] = -design["gain"]["k_position"], -design["gain"]["k_velocity"]
    injection = np.zeros(size)
    if delay_samples:
        opened[:n, n] = b
        opened[n:-1, n+1:] = np.eye(delay_samples - 1)
        injection[-1] = 1.
    else:
        injection[:] = b
    return ReturnRatio(p["dt"], opened + np.outer(injection, command), command, injection)


def timing_check(design, delay_samples, tau_ms, min_pm_deg=45., min_gm_db=6., max_ms=2.):
    if not (all(math.isfinite(x) for x in (min_pm_deg, min_gm_db, max_ms))
            and 0 <= min_pm_deg <= 180 and min_gm_db >= 0 and max_ms >= 1):
        raise ValueError("invalid screening thresholds")
    m = timing_loop(design, delay_samples, tau_ms).margins()
    warnings = []
    if not m["stable"]:
        warnings.append("unstable_with_timing")
    else:
        if m["pm_deg"] is None or m["pm_deg"] < min_pm_deg:
            warnings.append("phase_margin_low_or_unknown")
        if m["gm_up_db"] is None or m["gm_up_db"] < min_gm_db:
            warnings.append("gain_margin_low_or_unknown")
        if m["ms"] > max_ms:
            warnings.append("sensitivity_peak_high")
    return dict(delay_samples=delay_samples, tau_ms=tau_ms, margins=m, warnings=warnings,
                passed=not warnings, thresholds=dict(min_pm_deg=min_pm_deg,
                min_gm_up_db=min_gm_db, max_ms=max_ms),
                scope="Local state feedback only. No ESO, integral, limits or hardware guarantee.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inertia", type=float, default=.039, help="kg m^2, assumed load")
    parser.add_argument("--damping", type=float, default=.30, help="N.m s/rad, nonnegative")
    parser.add_argument("--dt", type=float, default=.001, help="seconds")
    parser.add_argument("--q-position", type=float, default=1600.)
    parser.add_argument("--q-velocity", type=float, default=1.)
    parser.add_argument("--r-torque", type=float, default=.2)
    parser.add_argument("--command-delay-samples", type=int, help="integer command queue length")
    parser.add_argument("--torque-lag-ms", type=float, help="first-order time constant, in ms")
    parser.add_argument("--timing-report", type=Path, help="use a validated log fit as a stress case")
    parser.add_argument("--margins", action="store_true",
                        help="include a frequency sweep, automatic with timing or margin thresholds")
    parser.add_argument("--min-pm-deg", type=float, help="minimum phase margin (default 45 degrees)")
    parser.add_argument("--min-gm-db", type=float, help="minimum upward gain margin (default 6 dB)")
    parser.add_argument("--max-ms", type=float, help="maximum sensitivity peak Ms (default 2)")
    parser.add_argument("--require-margins", action="store_true",
                        help="require explicit timing and fail on timing warnings")
    parser.add_argument("--output", type=Path, default=Path("results/lqr_design.json"))
    args = parser.parse_args()
    try:
        result = design_lqr(args.inertia, args.damping, args.dt,
                            args.q_position, args.q_velocity, args.r_torque)
        delay, tau = args.command_delay_samples, args.torque_lag_ms
        diagnostics = {}
        if args.timing_report:
            from tools.actuator_timing import load_stress_timing
            if delay is not None or tau is not None:
                raise ValueError("choose a timing report or manual timing, not both")
            if args.timing_report.resolve() == args.output.resolve():
                raise ValueError("refusing to overwrite the timing report")
            delay, tau = load_stress_timing(args.timing_report, args.dt, diagnostics=diagnostics)
        has_timing = delay is not None or tau is not None
        if args.require_margins and not has_timing:
            raise ValueError("--require-margins needs explicit timing or a timing report")
        thresholds = {k: v for k, v in vars(args).items()
                      if k in ("min_pm_deg", "min_gm_db", "max_ms") and v is not None}
        if has_timing or args.margins or thresholds:
            check = timing_check(result, delay or 0, tau or 0., **thresholds)
            check["source"] = ("readback_stress_only" if args.timing_report else
                               "manual" if has_timing else "ideal")
            if args.timing_report:
                check["timing_report"] = diagnostics
                if diagnostics["period_mismatch"]:
                    print(diagnostics["warning"], file=sys.stderr)
                    check["warnings"].append("timing_period_mismatch")
                    check["passed"] = False
            result["timing_check"] = check
        if ((ROOT / "profiles") in args.output.resolve().parents or args.output.is_symlink()
                or (args.output.exists() and args.output.stat().st_nlink > 1)):
            raise ValueError("output must not overwrite a profile or a linked file")
    except (OSError, ArithmeticError, ValueError, np.linalg.LinAlgError) as error:
        parser.error(str(error))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    fields = ("gain", "closed_loop_poles", "spectral_radius", "timing_check", "scope")
    print(json.dumps({key: result[key] for key in fields if key in result}, indent=2))
    print(f"Saved {args.output}")
    if args.require_margins and not result["timing_check"]["passed"]:
        raise SystemExit("timing stress check failed")


if __name__ == "__main__":
    main()
