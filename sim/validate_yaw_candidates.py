#!/usr/bin/env python3
"""Paired nonlinear GM6020 Yaw checks of three frozen native C configurations.

Build libyaw_controller.so first, then run
python3 sim/validate_yaw_candidates.py --selection build/selection.json --output build/validation.json

The exit status checks experiment integrity. See acceptance for performance.
No selected controller is installed and no CAN traffic is sent.
"""
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import platform
from statistics import fmean
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np

from sim.c_core import Config, Core
from sim.motor_envelope import MotorEnvelope, actuator_limit
from sim.run_benchmarks import DT, RAMP, config_dict
from sim.run_motor_profiles import WireCodec, make_scenario
from sim.run_sensitivity import DURATION, file_hash, run_trial
from tools.check_motor_profiles import validate_profile

PROFILE = ROOT / "profiles/gm6020_current.json"
CONFIG_FIELDS = {name for name, _ in Config._fields_}
LABELS = ("baseline", "half_gain", "selected")
TUNABLE = {"k_position", "k_velocity", "k_integral", "eso_gain", "eso_bandwidth_rad_s"}
SEEDS = (7401, 7402, 7403, 7404, 7405)
# Command delay in ticks, synchronous feedback period in ticks, plant J multiplier.
CASES = {
    "primary": (1, 1, 1.),
    "feedback_500hz": (1, 2, 1.),
    "command_5ms": (5, 1, 1.),
    "command_10ms": (10, 1, 1.),
    "inertia_075_command_10ms": (10, 1, .75),
}
RULES = {
    "primary_max_mean_paired_rmse_change_percent": 5.,
    "primary_max_mean_peak_and_command_rms_ratio": 1.05,
    "primary_saturation_increase_allowed": False,
    "stress_improvement_min_percent": 5.,
    "stress_improvement_min_seeds": 4,
    "stress_min_improved_cases": 2,
    "stress_max_mean_paired_rmse_change_percent": 10.,
}
SATURATION = ("command_at_limit_fraction", "controller_hard_limit_fraction",
              "envelope_limited_interval_fraction")
METRICS = ("position_rmse_deg", "position_max_abs_error_deg", "command_rms_nm",
           "controller_slew_limit_fraction", *SATURATION)
SOURCES = ("sim/validate_yaw_candidates.py", "sim/run_sensitivity.py", "sim/run_benchmarks.py",
           "sim/run_motor_profiles.py", "sim/feedback_timing.py", "sim/motor_envelope.py",
           "sim/c_core.py", "tools/check_motor_profiles.py", "src/yaw_controller.c",
           "src/gm6020.c", "include/yaw_controller.h", "include/gm6020.h")


def unique_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key}")
        result[key] = value
    return result


def load_candidates(selection, profile, core):
    """Reject implicit ctypes defaults and changes to the plant or protections."""
    validate_profile(profile)
    if profile["protocol"]["kind"] != "gm6020_current_v1_4" or profile["dt_s"] != DT:
        raise ValueError("expected GM6020 current-mode simulation at 1 kHz")
    choices = selection.get("candidates") if isinstance(selection, dict) else None
    if isinstance(selection, dict) and selection.get("selection_passed", True) is not True:
        raise ValueError("selection failed the development criteria")
    if not isinstance(choices, dict) or not set(LABELS) <= choices.keys():
        raise ValueError(f"expected candidates {LABELS}")
    reference = profile["controller"]
    checked = {}
    for label in LABELS:
        cfg = choices[label]
        if not isinstance(cfg, dict) or cfg.keys() != CONFIG_FIELDS:
            raise ValueError(f"{label} must contain exactly the complete C configuration")
        expected = reference.copy()
        if label == "half_gain":
            expected["eso_gain"] *= .5
        for name, value in cfg.items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"invalid {label}.{name}")
            if (label != "selected" or name not in TUNABLE) and value != expected[name]:
                raise ValueError(f"unexpected change to {label}.{name}")
        native = Config(**cfg)
        core.init(native)
        checked[label] = config_dict(native)
    return checked


def scenario_for(profile, case):
    delay, period, inertia_scale = CASES[case]
    nominal = make_scenario(profile, 2., 5.)
    plant = replace(nominal.plant, command_delay_samples=delay,
                    inertia_kg_m2=nominal.plant.inertia_kg_m2 * inertia_scale)
    return replace(nominal, name=case, plant=plant), period


def run_candidate(core, profile, config, seed, case="primary"):
    """Evaluate one configuration on a shared plant with a caller-supplied seed."""
    scenario, period = scenario_for(profile, case)
    motor = profile["motor"]
    envelope = MotorEnvelope(scenario.torque_cap_nm, motor["zero_speed_anchor_nm"],
                             motor["no_load_speed_rad_s"])
    codec = WireCodec(profile, core.lib)
    try:
        if not isinstance(config, dict) or config.keys() != CONFIG_FIELDS:
            raise ValueError("expected full native C configuration")
        cfg = config_dict(Config(**config))
        trace, result = run_trial(
            core, scenario, cfg, seed, duration=DURATION, substeps=4,
            limiter=lambda u, v: actuator_limit(u, v, envelope),
            quantizer=codec, controller_config=cfg, feedback_period_samples=period)
        result["wire_codec"] = codec.metrics()
        # Keep the report strict JSON even when a numerical failure is injected.
        json.dumps(result, allow_nan=False)
        if not result["completed"]:
            return result
        if (len(trace) != round(DURATION / DT) + 1 or len(codec.records) != len(trace)
                or not np.isfinite(trace).all()):
            raise ValueError("incomplete or nonfinite C trace")
        if result["actual_c_config"] != cfg:
            raise ValueError("native configuration mismatch")
        if result["feedback_timing"]["period_samples"] != period:
            raise ValueError("feedback period mismatch")
        return result
    except (ArithmeticError, KeyError, RuntimeError, TypeError, ValueError) as exc:
        return {"completed": False, "failure": str(exc), "first_latched_fault": None}


def valid_result(result):
    if (not isinstance(result, dict) or result.get("completed") is not True
            or result.get("failure") is not None or "first_latched_fault" not in result
            or result["first_latched_fault"] is not None
            or type(result.get("fault_sample_count")) is not int or result["fault_sample_count"] != 0
            or result.get("evaluation_start_s") != RAMP or result.get("evaluation_end_s") != DURATION
            or result.get("actual_last_sample_s") != DURATION):
        return False
    for key in METRICS:
        value = result.get(key)
        if (type(value) not in (int, float) or not math.isfinite(value) or value < 0
                or (key.endswith("_fraction") and value > 1)):
            return False
    return result["position_rmse_deg"] <= result["position_max_abs_error_deg"]


def summarize(name, rows):
    """No partial trajectory or subset of the paired seeds can pass."""
    if (len(rows) != len(SEEDS) or {r.get("seed") for r in rows} != set(SEEDS)
            or any(set(r.get("variants", {})) != set(LABELS) for r in rows)):
        raise ValueError(f"missing or duplicate {name} seeds or incomplete variants")
    for row in rows:
        base = row["variants"]["baseline"]
        changes = {}
        for label, result in row["variants"].items():
            changes[label] = None
            if valid_result(base) and base["position_rmse_deg"] > 0 and valid_result(result):
                changes[label] = 100. * (result["position_rmse_deg"] / base["position_rmse_deg"] - 1.)
        row["rmse_change_percent"] = changes

    summary = {}
    for label in LABELS:
        changes = {r["seed"]: r["rmse_change_percent"][label] for r in rows}
        valid = [delta for delta in changes.values() if delta is not None]
        stats = summary[label] = {
            "invalid_pair_seeds": [s for s, d in changes.items() if d is None],
            "regressed_seeds": [s for s, d in changes.items() if d is not None and d > 0],
            "improved_pair_count": sum(d < 0 for d in valid),
            "mean_paired_rmse_change_percent": None, "passed": False,
        }
        if len(valid) != len(SEEDS):
            continue
        stats.update({key: fmean(r["variants"][label][key] for r in rows) for key in METRICS})
        delta = stats["mean_paired_rmse_change_percent"] = fmean(valid)
        if label == "baseline":
            stats["passed"] = True
        elif name == "primary":
            baseline = summary["baseline"]
            ratio = RULES["primary_max_mean_peak_and_command_rms_ratio"]
            stats["passed"] = (
                delta <= RULES["primary_max_mean_paired_rmse_change_percent"] + 1e-10
                and all(stats[k] <= ratio * baseline[k]
                        for k in ("position_max_abs_error_deg", "command_rms_nm"))
                and all(stats[k] <= baseline[k] for k in SATURATION))
        else:
            stats["passed"] = (
                delta <= -RULES["stress_improvement_min_percent"] + 1e-10
                and stats["improved_pair_count"] >= RULES["stress_improvement_min_seeds"])
    return summary


def assess(cases, unchanged):
    if set(cases) != set(CASES):
        raise ValueError("incomplete case matrix")
    for name, case in cases.items():
        case["summary"] = summarize(name, case["trials"])
    valid = unchanged and all(not stat["invalid_pair_seeds"] for case in cases.values()
                              for stat in case["summary"].values())
    acceptance = {}
    for label in LABELS[1:]:
        stress = {k: v["summary"][label] for k, v in cases.items() if k != "primary"}
        improved = [name for name, stats in stress.items() if stats["passed"]]
        limit = RULES["stress_max_mean_paired_rmse_change_percent"]
        regressions = [name for name, stats in stress.items()
                       if stats["mean_paired_rmse_change_percent"] is not None
                       and stats["mean_paired_rmse_change_percent"] > limit + 1e-10]
        primary = cases["primary"]["summary"][label]["passed"]
        acceptance[label] = {
            "primary_passed": primary, "improved_stress_cases": improved,
            "excessive_stress_regressions": regressions,
            "passed": valid and primary and len(improved) >= RULES["stress_min_improved_cases"] and not regressions,
        }
    return valid, acceptance


def analyze(selection_path, library=None):
    core = Core(library)

    def provenance():
        return {"shared_library_sha256": file_hash(core.path), "profile_sha256": file_hash(PROFILE),
                "selection_sha256": file_hash(selection_path),
                "source_sha256": {name: file_hash(ROOT / name) for name in SOURCES}}

    initial = provenance()
    selection = json.loads(selection_path.read_text(), object_pairs_hook=unique_keys)
    profile = json.loads(PROFILE.read_text())
    configs = load_candidates(selection, profile, core)
    cases = {}
    for name in CASES:
        scenario, period = scenario_for(profile, name)
        rows = []
        for seed in SEEDS:
            variants = {label: run_candidate(core, profile, cfg, seed, name)
                        for label, cfg in configs.items()}
            rows.append({"seed": seed, "variants": variants})
        cases[name] = {"scenario": asdict(scenario), "feedback_period_samples": period, "trials": rows}
        print(f"Retained {name} ({len(rows)} paired seeds)", flush=True)
    unchanged = initial == provenance()
    valid, acceptance = assess(cases, unchanged)
    return {
        "schema_version": 1, "data_type": "SYNTHETIC GM6020 Yaw, native C controller and command codec",
        "scope": "Fixed paired noise seeds, simulated motor feedback. No hardware claims or profile updates.",
        "comparison": "100 * (candidate RMSE / baseline RMSE - 1) per seed. Negative means lower error.",
        "clock": {"dt_s": DT, "duration_s": DURATION, "evaluation_start_s": RAMP, "rk4_substeps": 4},
        "provenance": initial, "inputs_unchanged": unchanged, "seeds": list(SEEDS),
        "dependencies": {"python": platform.python_version(), "numpy": np.__version__},
        "actual_c_configs": configs, "rules": RULES, "cases": cases,
        "experiment_valid": valid, "acceptance": acceptance,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--selection", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--library", type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    if (output == args.selection.resolve() or PROFILE.parent in output.parents or
            output.suffix != ".json" or args.output.is_symlink() or
            (output.is_file() and output.stat().st_nlink > 1)):
        parser.error("output must be separate from the selection and motor profiles")
    try:
        report = analyze(args.selection, args.library)
        payload = json.dumps(report, indent=2, allow_nan=False)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(payload + "\n")
    except (OSError, ValueError, OverflowError, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps(report["acceptance"], indent=2))
    if not report["experiment_valid"]:
        raise SystemExit("invalid experiment, retained trials in output report")


if __name__ == "__main__":
    main()
