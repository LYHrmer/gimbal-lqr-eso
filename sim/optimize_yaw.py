#!/usr/bin/env python3
"""Finite GM6020 Yaw design experiment. Writes candidates, never a motor profile."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.analyze_local_dynamics import sha256
from sim.c_core import Config, Core
from sim.frequency_response import YawLoop
from tools.tune_lqr import design_lqr

PROFILE = ROOT / "profiles/gm6020_current.json"
# Q_velocity = 1 fixes the common scaling ambiguity of Q and R.
GRID = dict(q_position=[1200., 1600., 2000., 2400.], r=[.2, .25, .32],
            bandwidth=[40., 60., 80.], g=[.4, .6, .8], ki_per_kp=[2., 4., 6.])
DEV_SEEDS = (4310, 4311, 4312)
INERTIAS = (.75, 1., 1.25)
LIMITS = dict(min_pm_deg=45., min_gm_up_db=6., max_ms=2., min_stress_pm_deg=3.)


@lru_cache(None)
def gains(j, b, dt, qp, r):
    return design_lqr(j, b, dt, qp, 1., r)["gain"]


def controller(profile, params):
    base = profile["controller"]
    gain = gains(base["inertia_kg_m2"], base["damping_nm_s_rad"], profile["dt_s"],
                 params["q_position"], params["r"])
    return dict(base, **gain, k_integral=params["ki_per_kp"]*gain["k_position"],
                eso_bandwidth_rad_s=params["bandwidth"], eso_gain=params["g"])


def screen(profile, cfg):
    """Qualify 1 ms margins and guard against instability up to 10 ms.

    Extra pure command delay multiplies this return ratio by z^-n. Thus the
    first loss-of-stability delay can be checked without nine full Bode scans.
    Independently check integer-delay poles including the stressed cases.
    """
    config = Config(**cfg)
    dt = profile["dt_s"]
    lag = profile["actuator_dynamic_assumptions"]["torque_lag_s"]
    rows = []
    for j in INERTIAS:
        loop = YawLoop(config, dt, lag, 1, j)
        m = loop.margins(801)
        if not m["stable"] or len(m["gain_crossings"]) != 1 or m["gm_up_db"] is None:
            return dict(qualified=False, reason="unstable or unresolved margins")
        fc = m["gain_crossings"][0]["hz"]
        rows.append(dict(j=j, pm=m["pm_deg"], gm=m["gm_up_db"], ms=m["ms"],
                         stress_pm=m["pm_deg"] - 9*dt*360*fc,
                         worst_radius=max(YawLoop(config, dt, lag, d, j).rho for d in (5, 10))))
    summary = dict(min_pm_deg=min(t["pm"] for t in rows), min_gm_up_db=min(t["gm"] for t in rows),
                   max_ms=max(t["ms"] for t in rows), min_stress_pm_deg=min(t["stress_pm"] for t in rows),
                   worst_stress_radius=max(t["worst_radius"] for t in rows))
    summary["qualified"] = summary["worst_stress_radius"] < 1 and all(
        summary[k] <= v if k.startswith("max") else summary[k] >= v for k, v in LIMITS.items())
    return summary


def screen_grid(profile):
    rows = []
    for values in product(*GRID.values()):
        params = dict(zip(GRID, values))
        cfg = controller(profile, params)
        rows.append(dict(design=params, screening=screen(profile, cfg)))
    return rows

# The development search and independent assessment share only the simulator.
# No holdout result is read by this script.
@lru_cache(None)
def worker_core():
    return Core()


def simulate(job):
    from sim.validate_yaw_candidates import run_candidate, valid_result
    profile, cfg, seeds, cases = job
    metrics = {}
    for case in cases:
        rows = [run_candidate(worker_core(), profile, cfg, seed, case) for seed in seeds]
        if not all(valid_result(row) for row in rows):
            raise RuntimeError(f"Invalid development run in {case} with {cfg}")
        metrics[case] = {key: [row[key] for row in rows] for key in
                         ("position_rmse_deg", "position_max_abs_error_deg", "command_rms_nm",
                          "controller_slew_limit_fraction", "controller_hard_limit_fraction")}
    return metrics


def rank(trials, reference):
    """Lexicographic feasibility then weighted mean paired RMSE ratio."""
    p, base = trials["primary"], reference["primary"]
    ratios = {case: float(np.mean(np.array(entry["position_rmse_deg"]) /
                                   reference[case]["position_rmse_deg"]))
              for case, entry in trials.items()}
    within = (ratios["primary"] <= 1.05 and
              all(np.mean(p[k]) <= 1.05*np.mean(base[k]) for k in
                  ("position_max_abs_error_deg", "command_rms_nm")) and
              max(p["controller_hard_limit_fraction"]) == 0 and
              max(ratios.values()) <= 1.10)
    # Primary counts four times as much as each of the four stresses.
    score = (sum(ratios.values()) + 3*ratios["primary"])/8
    return dict(eligible=bool(within), mean_ratio=ratios, score=score)


def search(profile, workers):
    from sim.validate_yaw_candidates import CASES
    from tools.check_motor_profiles import validate_profile
    validate_profile(profile)
    if profile["dt_s"] != .001 or profile["name"] != "gm6020_current_v1_4":
        raise ValueError("Expected GM6020 Yaw profile at 1 kHz")
    base = profile["controller"]
    rows = screen_grid(profile)
    qualified = [r for r in rows if r["screening"]["qualified"]]
    if not qualified:
        raise ValueError("No locally feasible candidate")
    print(f"Linear screen: {len(qualified)} / {len(rows)}", flush=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        tasks = [(profile, controller(profile, r["design"]), DEV_SEEDS[:1], ["primary"])
                 for r in qualified]
        for r, result in zip(qualified, pool.map(simulate, tasks)):
            r["first_seed_rmse_deg"] = result["primary"]["position_rmse_deg"][0]
        # Include the best primary design for every observer setting, even
        # when that family would be lost to the global primary shortlist.
        ordered = sorted(qualified, key=lambda r: r["first_seed_rmse_deg"])
        finalists, seen = [], set()
        for i, row in enumerate(ordered):
            family = (row["design"]["bandwidth"], row["design"]["g"])
            if i < 16 or family not in seen:
                finalists.append(row)
            seen.add(family)
        print(f"Paired development cases: {len(finalists)} finalists", flush=True)
        tasks = [(profile, cfg, DEV_SEEDS, list(CASES)) for cfg in
                 [base] + [controller(profile, r["design"]) for r in finalists]]
        reference, *runs = pool.map(simulate, tasks)
        for row, result in zip(finalists, runs):
            row["development"] = result
            row["rank"] = rank(result, reference)
    best = min((row for row in finalists if row["rank"]["eligible"]),
               key=lambda row: row["rank"]["score"], default=None)
    report = dict(scope="synthetic GM6020 Yaw design, no profile updates", grid=GRID,
                development_seeds=DEV_SEEDS, nominal_limits_and_10ms_pm=LIMITS,
                inertia_multipliers=INERTIAS, baseline_development=reference,
                experiments=rows, selection_passed=best is not None)
    if best is not None:
        report.update(selected_design=best["design"], development_rank=best["rank"],
                      candidates=dict(baseline=base, half_gain=dict(base, eso_gain=base["eso_gain"]*.5),
                                      selected=controller(profile, best["design"])))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("--workers must be positive")
    if (PROFILE.parent in args.output.resolve().parents or args.output.suffix != ".json"
            or args.output.is_symlink() or (args.output.exists() and args.output.stat().st_nlink > 1)):
        parser.error("select a separate JSON file outside motor profiles")
    from sim.validate_yaw_candidates import SOURCES
    sources = (*SOURCES, "sim/optimize_yaw.py", "sim/analyze_local_dynamics.py",
               "sim/frequency_response.py", "tools/tune_lqr.py", "profiles/gm6020_current.json",
               "build/libyaw_controller.so")
    before = {name: sha256(ROOT/name) for name in sources}
    report = search(json.loads(PROFILE.read_text()), args.workers)
    if any(sha256(ROOT/name) != digest for name, digest in before.items()):
        raise RuntimeError("Source or library changed during search")
    report["sha256"] = before
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, allow_nan=False, indent=2)+"\n")
    if not report["selection_passed"]:
        raise SystemExit("No candidate satisfied development criteria. Trials retained.")
    print(json.dumps([report["selected_design"], report["development_rank"]], indent=2))


if __name__ == "__main__":
    main()
