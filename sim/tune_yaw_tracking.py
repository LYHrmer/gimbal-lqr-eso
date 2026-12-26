#!/usr/bin/env python3
"""Replay the published DM4310 Yaw controllers. Use --full to repeat the design search."""
import argparse
from dataclasses import replace
from itertools import product
import json
from pathlib import Path
from statistics import fmean
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))

from sim.analyze_local_dynamics import physical_zoh
from sim.c_core import Config, Core, Feedback, Reference
from sim.frequency_response import YawLoop
from sim.run_benchmarks import DT, IX, RAMP
from sim.run_motor_profiles import WireCodec, make_scenario
from sim.run_sensitivity import run_trial
from tools.actuator_timing import load_stress_timing
from tools.report_output import save_report
from tools.tune_lqr import design_lqr

PROFILE = ROOT / "profiles/dm4310_24v.json"
GRID = dict(q_position=[1200., 1600., 2000.], q_velocity=[1., 1.25, 1.5, 2.],
            eso_bandwidth_rad_s=[60., 70., 80.], eso_gain=[.8, 1.])
DEV_SEEDS = (4310, 4311)
TEST_SEEDS = (9371, 9372, 9373)
DEVELOPMENT = dict(nominal={}, loaded=dict(hz=2.5, degrees=4., factor=1.15, amplitude=.02))
# The quick comparison uses the published design inputs, never the test scores.
PUBLISHED = {
    "nominal_focus": dict(q_position=1600., q_velocity=1.5, eso_bandwidth_rad_s=70., eso_gain=1.),
    "both_loads": dict(q_position=2000., q_velocity=2., eso_bandwidth_rad_s=80., eso_gain=1.),
}
METRICS = ("position_rmse_deg", "position_max_abs_error_deg", "command_rms_nm",
           "controller_hard_limit_fraction", "controller_slew_limit_fraction")


def candidate(base, q_position, q_velocity, eso_bandwidth_rad_s, eso_gain):
    gains = design_lqr(base["inertia_kg_m2"], base["damping_nm_s_rad"], DT,
                       q_position, q_velocity, .2)["gain"]
    return dict(base, **gains, eso_gain=eso_gain, eso_bandwidth_rad_s=eso_bandwidth_rad_s)


def reversal(core, cfg, inertia, delay, lag, amplitude):
    """Isolate the transient with exact rigid-body ZOH, ideal sensing and native limits."""
    a, b = physical_zoh(inertia, cfg.damping_nm_s_rad, lag, DT)
    x = np.zeros(3)
    queue = [0.] * delay
    ctl = core.init(cfg)
    positions, commands = [], []
    for k, r in enumerate(np.repeat([0., amplitude, -amplitude], [1, 400, 400])):
        out = core.step(ctl, Feedback(x[0], x[1], 0., 0., True, False),
                        Reference(r, 0., 0., 0., True), DT)
        if out.status != int(k == 0):
            raise RuntimeError(f"unexpected controller status at sample {k}")
        positions.append(x[0])
        commands.append(out.torque_nm)
        queue.append(out.torque_nm)
        x = a @ x + b * queue.pop(0)
    error = (np.array(positions[401:]) + amplitude) / (2 * amplitude)
    missed = np.flatnonzero(abs(error) > .02)
    first = int(missed[-1]) + 1 if len(missed) else 0
    # Require the final 20 samples in band to count an observed settling time.
    return dict(overshoot_pct=100 * max(0., -float(min(error))),
                settling_ms=1000 * DT * first if first <= len(error) - 20 else None,
                command_rms_nm=float(np.sqrt(np.mean(np.square(commands[401:])))))


def tracking(core, profile, ctrl, scenario, seed):
    data, row = run_trial(core, scenario, ctrl, seed, duration=4.,
                          quantizer=WireCodec(profile, core.lib), controller_config=ctrl)
    if not row["completed"] or row["first_latched_fault"] is not None:
        raise RuntimeError(str(row["failure"] or row["first_latched_fault"]))
    u = data[data[:, IX["time_s"]] >= RAMP, IX["command_nm"]]
    return dict(seed=seed, increment_rms_nm=float(np.sqrt(np.mean(np.diff(u)**2))),
                **{k: row[k] for k in METRICS})


def measure(core, profile, ctrl, seeds, *, hz=2., degrees=5., factor=1.,
            amplitude=.025, timing=None, scan=True):
    scenario = make_scenario(profile, hz, degrees)
    plant = scenario.plant
    if timing is not None:
        delay, tau_ms = timing
        plant = replace(plant, command_delay_samples=delay, torque_lag_s=tau_ms / 1000.)
    plant = replace(plant, inertia_kg_m2=plant.inertia_kg_m2 * factor)
    delay, lag = plant.command_delay_samples, plant.torque_lag_s
    cfg = Config(**ctrl)
    loop = YawLoop(cfg, DT, lag, delay, factor)
    local = dict(stable=bool(loop.rho < 1.), spectral_radius=float(loop.rho))
    if scan:
        m = loop.margins(1201)
        local.update({k: m[k] for k in ("pm_deg", "gm_up_db", "ms")})
    row = dict(frequency_hz=hz, amplitude_deg=degrees, inertia_factor=factor,
               reverse_step_rad=2*amplitude, delay_samples=delay, tau_ms=lag*1000,
               local=local)
    if not local["stable"]:
        return row
    row["reversal"] = reversal(core, cfg, plant.inertia_kg_m2, delay, lag, amplitude)
    runs = [tracking(core, profile, ctrl, replace(scenario, plant=plant), s) for s in seeds]
    row["tracking"] = {k: fmean(run[k] for run in runs) for k in runs[0] if k != "seed"}
    row["runs"] = runs
    return row


def score(row, base):
    """Equal weight to tracking error and time to settle, relative to the baseline."""
    m = row["nominal"]["local"]
    if (not m["stable"] or (m["pm_deg"] or 0) < 45 or (m["gm_up_db"] or 0) < 6
            or m["ms"] > 2):
        return None
    ratios = []
    for name, case in row.items():
        if not case["local"]["stable"] or case["reversal"]["settling_ms"] is None:
            return None
        ref = base[name]
        ratios.extend([case["tracking"]["position_rmse_deg"] / ref["tracking"]["position_rmse_deg"],
                       case["reversal"]["settling_ms"] / ref["reversal"]["settling_ms"]])
    return fmean(ratios)


def select(core, profile):
    base = profile["controller"]

    def evaluate(cfg):
        return {key: measure(core, profile, cfg, DEV_SEEDS, **params)
                for key, params in DEVELOPMENT.items()}

    reference = evaluate(base)
    trials = [dict(name="baseline", config=base, metrics=reference, score=score(reference, reference))]
    for values in product(*GRID.values()):
        params = dict(zip(GRID, values))
        cfg = candidate(base, **params)
        if bytes(Config(**cfg)) == bytes(Config(**base)):
            continue
        row = evaluate(cfg)
        trials.append(dict(name="grid", parameters=params, config=cfg,
                           metrics=row, score=score(row, reference)))
    for trial in trials:
        trial["nominal_score"] = score({"nominal": trial["metrics"]["nominal"]}, reference)
    winners = {}
    for name, key in (("nominal_focus", "nominal_score"), ("both_loads", "score")):
        winners[name] = min((i for i, r in enumerate(trials) if r[key] is not None),
                            key=lambda i: trials[i][key])
    return trials, winners


def experiment(timing_path=None, *, full=False):
    profile = json.loads(PROFILE.read_text())
    if profile["dt_s"] != DT:
        raise ValueError("the native DM4310 trial uses 1 ms samples")
    core = Core()
    report = dict(scope="DM4310 Yaw simulation at 1 kHz", r_torque=.2, test_seeds=TEST_SEEDS,
                  mode="search" if full else "published")
    cases = dict(nominal={})
    if timing_path:
        diagnostics = {}
        timing = load_stress_timing(timing_path, DT, axis="yaw", diagnostics=diagnostics)
        report.update(timing_source="readback_hypothesis", timing_diagnostics=diagnostics)
    elif full:
        timing = (1, 8.)
        report["timing_source"] = "synthetic"
    base = profile["controller"]
    choices = {"baseline": base}
    if full:
        trials, winners = select(core, profile)
        choices.update({name: trials[i]["config"] for name, i in winners.items()})
        report.update(grid=GRID, development_seeds=DEV_SEEDS, trials=trials, selected_indices=winners)
        cases.update(lighter=dict(hz=1.7, degrees=5.5, factor=.9, amplitude=.0275),
                     heavier=dict(hz=2.8, degrees=3.5, factor=1.10, amplitude=.0225))
    else:
        choices.update({name: candidate(base, **params) for name, params in PUBLISHED.items()})
        report.update(controllers=choices, published_parameters=PUBLISHED)
    if full or timing_path:
        cases["timing"] = dict(timing=timing)
    # Evaluate the same native controllers on the same test seeds in both modes.
    tests = {}
    for name, params in cases.items():
        tests[name] = {key: measure(core, profile, cfg, TEST_SEEDS, scan=full, **params)
                       for key, cfg in choices.items()}
    return dict(report, tests=tests)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--full", action="store_true", help="search 72 settings and run all load and timing cases")
    p.add_argument("--timing-report", type=Path, help="use the fitted timing as an extra test case")
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    try:
        result = experiment(args.timing_report, full=args.full)
        output = save_report(args.output, result)
    except (OSError, ValueError, ArithmeticError, RuntimeError) as exc:
        p.error(str(exc))
    print(output)
    if warning := result.get("timing_diagnostics", {}).get("warning"):
        print(warning, file=sys.stderr)
    if not args.full:
        print("Replaying published settings. Use --full to search again.")
    for name, index in result.get("selected_indices", {}).items():
        print(name, result["trials"][index].get("parameters", "baseline"))
    for name, rows in result["tests"].items():
        for key, row in rows.items():
            if not row["local"]["stable"]:
                print(name, key, "locally unstable")
                continue
            print(name, key, "RMSE (deg)", row.get("tracking", {}).get("position_rmse_deg"),
                  "settling (ms)", row.get("reversal", {}).get("settling_ms"))


if __name__ == "__main__":
    main()
