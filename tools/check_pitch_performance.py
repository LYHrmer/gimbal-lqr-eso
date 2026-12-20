"""Recompute the pitch CI verdict from a full simulation report."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.run_pitch_profiles import (
    DEVELOPMENT_SEEDS, HOLDOUT_SEEDS, assess_group, cases, load_profiles, primary_trial_failures,
)


def check_report(report):
    """Reject invalid evidence even when a development performance miss is allowed."""
    if report["phase"] != "full" or report["source_unchanged_during_run"] is not True:
        raise ValueError("expected a complete run with stable sources")
    profiles = load_profiles()
    if set(report["profiles"]) != {profile["name"] for profile in profiles}:
        raise ValueError("unexpected pitch profile inventory")
    planned_cases = [asdict(case) for case in cases()]
    if report["preselected_cases"] != planned_cases:
        raise ValueError("preselected pitch cases changed")

    results = {}
    for profile in profiles:
        name = profile["name"]
        entry = report["profiles"][name]
        if entry["integration_convergence"]["passed"] is not True:
            raise ValueError(f"{name}: integration refinement failed")
        if [row["case"] for row in entry["cases"]] != planned_cases:
            raise ValueError(f"{name}: incomplete or reordered stress cases")
        results[name] = {}
        for group, seeds in (("development", DEVELOPMENT_SEEDS), ("holdout", HOLDOUT_SEEDS)):
            rows = entry[group]
            verdict = assess_group(profile, rows, seeds)
            if not verdict["passed"]:
                invalid = primary_trial_failures(profile, rows, seeds)
                if invalid:
                    raise ValueError(f"{name}/{group}: " + "; ".join(invalid))
            if verdict != entry[group + "_acceptance"]:
                raise ValueError(f"{name}/{group}: stored acceptance differs from metrics")
            results[name][group] = verdict

    complete = all(group["passed"] for groups in results.values() for group in groups.values())
    if report["all_primary_acceptance_passed"] is not complete:
        raise ValueError("inconsistent full performance verdict")
    return {
        "holdout_passed": all(groups["holdout"]["passed"] for groups in results.values()),
        "all_primary_acceptance_passed": complete,
        "profiles": results,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    try:
        verdict = check_report(json.loads(args.report.read_text(encoding="utf-8")))
    except (OSError, KeyError, TypeError, ValueError) as error:
        parser.error(f"invalid pitch report: {error}")
    print(json.dumps(verdict, indent=2, allow_nan=False))
    return 0 if verdict["holdout_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
