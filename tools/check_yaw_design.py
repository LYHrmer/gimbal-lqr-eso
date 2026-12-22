#!/usr/bin/env python3
"""Cross-check the frozen GM Yaw design, local margins and paired holdout trials."""
import argparse
import cmath
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.analyze_local_dynamics import EPSILONS, MATRIX_TOLERANCE, RADIUS_TOLERANCE, sha256
from sim.c_core import Config, Core
from sim.frequency_response import YawLoop
from sim.optimize_yaw import DEV_SEEDS, INERTIAS, LIMITS, controller
from sim.validate_yaw_candidates import (CASES, LABELS, PROFILE, RULES, SEEDS,
                                         assess, load_candidates, scenario_for, unique_keys)
from sim.verify_frequency_response import DB_TOLERANCE, MIN_COHERENCE, PHASE_TOLERANCE_DEG, TONES_HZ


def check(selection, digest, frequency, validation):
    def require(ok, reason):
        if not ok:
            raise ValueError(reason)

    profile = json.loads(PROFILE.read_text())
    provenance = validation["provenance"]
    require(frequency["sha256"]["selection"] == digest == provenance["selection_sha256"],
            "reports do not use the supplied selection")
    require(frequency["sha256"]["shared_library"] == provenance["shared_library_sha256"],
            "the two simulations used different C libraries")
    require(selection["selection_passed"] is True and selection["development_rank"]["eligible"] is True,
            "development screening failed")
    require(selection["development_seeds"] == list(DEV_SEEDS) and validation["seeds"] == list(SEEDS)
            and not set(DEV_SEEDS).intersection(SEEDS), "invalid development/validation split")
    configs = load_candidates(selection, profile, Core())
    require(validation["actual_c_configs"] == configs and validation["rules"] == RULES,
            "unexpected holdout configuration or rules")
    chosen = controller(profile, selection["selected_design"])
    require(all(math.isclose(chosen[k], v, rel_tol=1e-8)
                for k,v in selection["candidates"]["selected"].items()), "gain mismatch")
    for label, config in configs.items():
        require(frequency["variants"][label] == config, "local and nonlinear configurations differ")
    require(validation["clock"] == dict(dt_s=.001, duration_s=6., evaluation_start_s=2., rk4_substeps=4),
            "unexpected nonlinear simulation timing")
    cases = validation["cases"]
    for name in CASES:
        case = cases[name]
        scenario, period = scenario_for(profile, name)
        require(case["scenario"] == asdict(scenario) and case["feedback_period_samples"] == period,
                f"altered scenario {name}")
        for row in case["trials"]:
            for label in LABELS:
                trial = row["variants"][label]
                require(trial["actual_c_config"] == configs[label] and
                        trial["feedback_timing"]["period_samples"] == period,
                        f"unexpected controller or timing in {name}")
    # Recompute acceptance from individual trials, ignoring cached means/flags.
    valid, result = assess(cases, validation["inputs_unchanged"] is True)
    require(valid and validation["experiment_valid"] is True, "invalid trial matrix")
    require(frequency["cross_checks_passed"] is True, "C cross-checks failed")
    require(frequency["dt_s"] == .001 and frequency["actuator_lag_s"] == .002, "timing mismatch")
    selected = [r for r in frequency["cases"] if r["variant"] == "selected"]
    require(len(selected) == 9 and {(r["inertia_multiplier"], r["delay_samples"]) for r in selected}
            == {(j, d) for j in INERTIAS for d in (1, 5, 10)}, "incomplete local cases")
    for row in selected:
        d, j = row["delay_samples"], row["inertia_multiplier"]
        model = YawLoop(Config(**configs["selected"]), .001, .002, d, j)
        m = model.margins(points=12001)
        require(m["stable"] and row["margins"]["stable"] and len(m["gain_crossings"]) == 1,
                "selected controller is unstable or crossing ambiguous")
        for key in ("pm_deg", "gm_up_db", "ms", "spectral_radius"):
            require(math.isclose(m[key], row["margins"][key], rel_tol=1e-6), f"inconsistent {key}")
        if d == 1:
            require(m["pm_deg"] >= LIMITS["min_pm_deg"] and m["gm_up_db"] >= LIMITS["min_gm_up_db"]
                    and m["ms"] <= LIMITS["max_ms"], "nominal delay margin requirements failed")
        if d == 10:
            require(m["pm_deg"] >= LIMITS["min_stress_pm_deg"], "delay stress margin failed")
        injection = row["injection"]
        require(injection["passed"] is True and injection["limiter_or_fault_samples"] == 0 and
                [s["frequency_hz"] for s in injection["samples"]] == list(TONES_HZ)
                and all(s["passed"] is True for s in injection["samples"]), "missing C frequency evidence")
        for s in injection["samples"]:
            value = model.loop(s["frequency_hz"])
            phase_delta = math.remainder(s["measured_phase_deg"] - math.degrees(cmath.phase(value)), 360.)
            require(s["coherence"] >= MIN_COHERENCE and abs(phase_delta) <= PHASE_TOLERANCE_DEG
                    and abs(s["measured_db"]-20*math.log10(abs(value))) <= DB_TOLERANCE,
                    "inconsistent injected response")
        require([t["epsilon"] for t in row["jacobian"]] == list(EPSILONS)
                and all(0 <= t["matrix_error"] <= MATRIX_TOLERANCE
                        and 0 <= t["radius_error"] <= RADIUS_TOLERANCE for t in row["jacobian"]),
                "invalid numerical Jacobian")
    require(result["selected"]["passed"], "paired performance criteria failed")
    return result["selected"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--selection", type=Path, required=True)
    parser.add_argument("--reports", type=Path, required=True)
    args = parser.parse_args()
    paths = (args.selection, args.reports/"frequency.json", args.reports/"validation.json")
    try:
        s, f, v = (json.loads(p.read_text(), object_pairs_hook=unique_keys) for p in paths)
        print(json.dumps(check(s, sha256(args.selection), f, v), indent=2))
    except (OSError, KeyError, TypeError, ValueError, ArithmeticError, RuntimeError) as exc:
        parser.error(str(exc))
