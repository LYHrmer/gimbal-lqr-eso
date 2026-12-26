#!/usr/bin/env python3
"""Synthetic DM4310 Yaw timing, compliant transmission and gyro disturbance checks."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))

from sim.c_core import Config, Core, Feedback, Reference
from sim.frequency_response import YawLoop
from sim.run_benchmarks import reference_at
from sim.verify_frequency_response import verify_injection
from tools.actuator_timing import load_stress_timing


def transmitted(twist, relative_rate, stiffness, damping, half_gap):
    """Two flanks. An open gap transmits nothing, contact cannot pull a flank."""
    if not half_gap:
        return stiffness * twist + damping * relative_rate
    if abs(twist) <= half_gap:
        return 0.
    sign = 1. if twist > 0 else -1.
    return sign * max(0., stiffness * (abs(twist) - half_gap) + sign * damping * relative_rate)


def run_case(core, cfg, dt, delay, tau_ms, *, mode_hz=0., gap_deg=0., vibration=0., substeps=4):
    """Load-side feedback. References, saturation logic and gains stay fixed across trials."""
    j, b = cfg.inertia_kg_m2, cfg.damping_nm_s_rad
    # Synthetic split, preserving total rigid inertia and viscous drag.
    jm, jl = .2*j, .8*j
    reduced = jm * jl / j
    stiffness = reduced * (2*math.pi*mode_hz)**2
    damping = .3 * math.sqrt(stiffness * reduced)  # damping ratio 0.15
    gap = math.radians(gap_deg)/2
    if (gap and not mode_hz) or min(gap, mode_hz, vibration) < 0 or tau_ms <= 0:
        raise ValueError("invalid mechanical scenario")
    steps = max(substeps, math.ceil(2*dt/(tau_ms*.001)))
    h = dt / steps

    def derivative(x, held):
        pm, wm, pl, wl, torque = x
        if mode_hz:
            coupling = transmitted(pm-pl, wm-wl, stiffness, damping, gap)
            am = (torque-coupling)/jm - (b/j)*wm
            al = coupling/jl - (b/j)*wl
        else:
            am = al = (torque - b*wl) / j
        return np.array((wm, am, wl, al, (held-torque)*1000/tau_ms))

    controller = core.init(cfg)
    queue = deque([0.]*delay)
    x = np.zeros(5)
    samples = []
    for i in range(round(4/dt)):
        t = i*dt
        p, v, a = reference_at(t, 2., math.radians(5.))
        rate = x[3] + vibration * math.sin(2*math.pi*85*t)
        out = core.step(controller, Feedback(x[2], rate, 0., 0., True, False),
                        Reference(p, v, a, 0., True), dt)
        if out.status != int(i == 0):
            raise RuntimeError(f"unexpected status {out.status} at {t:g} s")
        if t >= 2.:
            samples.append((math.degrees(p-x[2]), out.torque_nm, bool(out.flags & 1),
                            bool(out.flags & 2), math.degrees(x[0]-x[2])))
        queue.append(out.torque_nm)
        held = queue.popleft()
        for _ in range(steps):
            k1 = derivative(x, held)
            k2 = derivative(x + h*k1/2, held)
            k3 = derivative(x + h*k2/2, held)
            k4 = derivative(x + h*k3, held)
            x += (h/6)*(k1+2*k2+2*k3+k4)
    error, u, limited, slew, twist = np.asarray(samples).T
    if not np.isfinite(samples).all():
        raise ArithmeticError("nonfinite synthetic trajectory")
    return dict(completed=True, substeps=steps, rmse_deg=float(np.sqrt(np.mean(error**2))),
                peak_deg=float(max(abs(error))), command_rms_nm=float(np.sqrt(np.mean(u**2))),
                increment_rms_nm=float(np.sqrt(np.mean(np.diff(u)**2))),
                torque_limited_samples=int(sum(limited)), slew_limited_samples=int(sum(slew)),
                peak_twist_deg=float(max(abs(twist))))


def analyze(timing_path=None):
    profile = json.loads((ROOT/"profiles/dm4310_24v.json").read_text())
    cfg = Config(**profile["controller"])
    core = Core()
    dt = profile["dt_s"]
    actuator = profile["actuator_dynamic_assumptions"]
    nominal = (actuator["command_delay_samples"], 1000.*actuator["torque_lag_s"])
    stress = load_stress_timing(timing_path, dt, axis="yaw") if timing_path else (1, 8.)
    cases = {}
    for name, params in {
        "nominal": {}, "timing": {}, "flex": dict(mode_hz=45.),
        "flex_gap": dict(mode_hz=45., gap_deg=.3), "vibration": dict(vibration=.02),
        "combined": dict(mode_hz=45., gap_deg=.3, vibration=.02)
    }.items():
        delay, tau = nominal if name == "nominal" else stress
        row = cases[name] = dict(delay_samples=delay, tau_ms=tau, mechanical_overrides=params)
        if not params:
            loop = YawLoop(cfg, dt, tau/1000., delay)
            row["local"] = loop.margins()
            if row["local"]["stable"]:
                inj = verify_injection(core, cfg, dt, tau/1000., delay, 1., loop.loop)
                row["injection"] = dict(passed=inj["passed"], tones=len(inj["samples"]))
        try:
            row.update(run_case(core, cfg, dt, delay, tau, **params))
        except (ArithmeticError, RuntimeError) as exc:
            row.update(completed=False, failure=str(exc))
    ok = all(c["completed"] and ("local" not in c or
             (c["local"]["stable"] and c["injection"]["passed"])) for c in cases.values())
    return dict(scope="Synthetic native C DM4310 Yaw. No hardware claims. Load-side feedback.",
                stress_source="readback_hypothesis" if timing_path else "synthetic",
                reference="2 Hz, 5 deg amplitude, score [2,4) s", dt_s=dt,
                integrity_passed=ok, cases=cases)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--timing-report", type=Path)
    p.add_argument("--output", required=True, type=Path)
    args = p.parse_args()
    if args.output.exists() or ROOT/"profiles" in args.output.resolve().parents:
        p.error("choose a new report path outside profiles")
    try:
        result = analyze(args.timing_report)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as out:
            out.write(json.dumps(result, indent=2, allow_nan=False)+"\n")
    except (ValueError, ArithmeticError, OSError, RuntimeError) as exc:
        p.error(str(exc))
    for name, row in result["cases"].items():
        print(name, "RMSE (deg)", row.get("rmse_deg", row.get("failure")))
    if not result["integrity_passed"]:
        raise SystemExit("incomplete run, unstable rigid linear case or injection mismatch")


if __name__ == "__main__":
    main()
