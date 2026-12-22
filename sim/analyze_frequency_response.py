#!/usr/bin/env python3
"""GM6020 Yaw local loop diagnostics and native C cross-checks."""
import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.analyze_local_dynamics import (EPSILONS, MATRIX_TOLERANCE, RADIUS_TOLERANCE,
                                        c_jacobian, sha256, spectral_radius)
from sim.c_core import Config, Core
from sim.frequency_response import YawLoop
from sim.validate_yaw_candidates import PROFILE, load_candidates, unique_keys
from sim.verify_frequency_response import verify_injection

SOURCES = ("sim/analyze_frequency_response.py", "sim/frequency_response.py",
           "sim/analyze_local_dynamics.py", "sim/verify_frequency_response.py",
           "sim/c_core.py", "src/yaw_controller.c", "include/yaw_controller.h",
           "sim/validate_yaw_candidates.py", "tools/check_motor_profiles.py",
           "profiles/gm6020_current.json")


def plot_nominal(path, loops):
    """All curves use the same plant, 1 ms delay and linear operating point."""
    fig, axes = plt.subplots(3, 2, figsize=(12, 11), constrained_layout=True)
    mag, phase, nyquist, sensitivity, tracking, noise = axes.flat
    f = np.geomspace(.2, 450, 1600)
    for (label, model), color in zip(loops.items(), ("#67778e", "#b94c24", "#9367ad", "#007669")):
        l = model.loop(f)
        ref, pn, vn = model.channels(f)
        styles = dict(color=color, lw=1.7, label=label.replace("_", " "))
        mag.semilogx(f, 20*np.log10(abs(l)), **styles)
        phase.semilogx(f, np.rad2deg(np.unwrap(np.angle(l))), **styles)
        nyquist.plot(l.real, l.imag, **styles)
        sensitivity.loglog(f, abs(1/(1+l)), **styles)
        sensitivity.loglog(f, abs(l/(1+l)), color=color, ls="--")
        tracking.semilogx(f, 20*np.log10(abs(ref)), **styles)
        # Per unit noise in SI. Do not add the two channels in dB.
        noise.loglog(f, abs(pn), **styles)
        noise.loglog(f, abs(vn), color=color, ls="--")
    mag.axhline(0, color="black", lw=.7)
    phase.axhline(-180, color="black", lw=.7)
    nyquist.plot(-1, 0, "kx", ms=9)
    nyquist.set(xlim=(-1.8, .6), ylim=(-1.8, 1.2), xlabel="Re L")
    nyquist.set_aspect("equal", adjustable="box")
    tracking.axhline(-3, color="black", lw=.7)
    for ax, title in zip(axes.flat, ("Return ratio (dB)", "Phase (degrees)",
            "Nyquist detail, positive frequencies", "Sensitivity S (solid) and T (dashed)",
            "Reference to angle, with derivatives (dB)", "Command per rad (solid) or rad/s (dashed)")):
        ax.set_title(title, loc="left", fontsize=11)
        ax.grid(True, alpha=.25)
        if ax is not nyquist:
            ax.set(xlabel="Frequency (Hz)", xlim=(f[0], f[-1]))
    mag.legend(ncol=2, fontsize=9)
    fig.suptitle("GM6020 Yaw   /   local simulation, nominal inertia, 1 ms delay", fontsize=15)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def analyze(core, selection=None):
    profile = json.loads(PROFILE.read_text())
    dt = profile["dt_s"]
    lag = profile["actuator_dynamic_assumptions"]["torque_lag_s"]
    base = profile["controller"]
    variants = dict(lqr_only=dict(base, k_integral=0., integral_limit_nm=0., eso_gain=0.),
                    baseline=base, half_gain=dict(base, eso_gain=base["eso_gain"]*.5))
    if selection is not None:
        variants.update(load_candidates(json.loads(selection.read_text(), object_pairs_hook=unique_keys),
                                        profile, core))
    rows, nominal = [], {}
    for label, params in variants.items():
        cfg = Config(**params)
        core.init(cfg)
        for j in (.75, 1., 1.25):
            for d in (1, 5, 10):
                model = YawLoop(cfg, dt, lag, d, j)
                if j == 1 and d == 1:
                    nominal[label] = model
                checks = []
                for eps in EPSILONS:
                    jac = c_jacobian(core, cfg, dt, model.physical, d, eps, include_inputs=True)
                    delta = float(np.max(abs(jac-np.c_[model.closed, model.inputs])))
                    error = abs(spectral_radius(jac[:, :len(jac)])-model.rho)
                    checks.append(dict(epsilon=eps, matrix_error=delta, radius_error=error,
                                       passed=delta <= MATRIX_TOLERANCE and error <= RADIUS_TOLERANCE))
                row = dict(variant=label, inertia_multiplier=j, delay_samples=d, jacobian=checks,
                           margins=model.margins(), channels=model.channel_metrics(), injection=None)
                if row["margins"]["stable"]:
                    row["injection"] = verify_injection(core, cfg, dt, lag, d, j, model.loop)
                rows.append(row)
    stable = [r for r in rows if r["margins"]["stable"]]
    passed = bool(stable) and all(c["passed"] for r in rows for c in r["jacobian"]) and all(
        r["injection"]["passed"] for r in stable)
    return dict(scope="Local synthetic linearization, no hardware, clamps, friction, quantization or jitter",
                loop_break="after saving controller command, before the actuator command queue",
                dt_s=dt, actuator_lag_s=lag, variants=variants, cases=rows,
                grid_hz=[.001, .5/dt], margin_grid_points=6001, channel_grid_points=2001,
                cross_checks_passed=passed, all_cases_stable=len(stable)==len(rows),
                stable_count=len(stable), injected_tones=sum(len(r["injection"]["samples"]) for r in stable)), nominal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--selection", type=Path, help="optional output from optimize_yaw.py")
    parser.add_argument("--library", type=Path)
    parser.add_argument("--output", type=Path, required=True, help="output directory")
    args = parser.parse_args()
    core = Core(args.library)
    inputs = {name: ROOT/name for name in SOURCES}
    inputs["shared_library"] = core.path
    if args.selection:
        inputs["selection"] = args.selection
    for path in (args.output/"frequency.json", args.output/"frequency.png"):
        if (path.is_symlink() or PROFILE.parent in path.resolve().parents or
                (path.exists() and any(path.samefile(item) for item in inputs.values()))):
            parser.error("output must not overwrite simulation inputs")
    before = {name: sha256(path) for name, path in inputs.items()}
    report, models = analyze(core, args.selection)
    if before != {name: sha256(path) for name, path in inputs.items()}:
        raise RuntimeError("Simulation inputs changed")
    report["sha256"] = before
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/"frequency.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    plot_nominal(args.output/"frequency.png", models)
    print(json.dumps({k: report[k] for k in ("cross_checks_passed", "all_cases_stable",
                                             "stable_count", "injected_tones")}))
    if not report["cross_checks_passed"]:
        raise SystemExit("C and frequency-domain results disagree")


if __name__ == "__main__":
    main()
