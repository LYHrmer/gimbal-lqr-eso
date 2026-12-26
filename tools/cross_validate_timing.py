#!/usr/bin/env python3
"""Train on each capture and score both frozen timing models on every other capture."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))

from tools.gimbal_fit import cross_validate_timing
from tools.gimbal_log import load_log


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--axis", choices=("yaw", "pitch"), required=True)
    p.add_argument("--input", nargs="+", type=Path, required=True,
                   help="two or more same-axis logs from the same rig, in report order")
    p.add_argument("--header", nargs="+", type=Path, help="one SYSI header per input, in order")
    p.add_argument("--start-angle-rad", nargs="+", type=float, help="one SYSI origin per CSV")
    p.add_argument("--torque-limit-nm", nargs="+", type=float, help="one shared limit or one per SYSI CSV")
    p.add_argument("--output", required=True, type=Path, help="new JSON report path")
    args = p.parse_args()
    n = len(args.input)
    if n < 2:
        p.error("supply at least two logs")
    if (ROOT / "profiles") in args.output.resolve().parents or args.output.exists():
        p.error("choose a new file outside profiles")

    def metadata(values, option, shared=False):
        if values is None:
            return [None] * n
        if shared and len(values) == 1:
            return values * n
        if len(values) != n:
            p.error(f"{option} needs one value per input")
        return values

    headers = metadata(args.header, "--header")
    origins = metadata(args.start_angle_rad, "--start-angle-rad")
    limits = metadata(args.torque_limit_nm, "--torque-limit-nm", shared=True)
    try:
        logs = [load_log(path, args.axis, header=headers[i], start_angle_rad=origins[i],
                         torque_limit_nm=limits[i]) for i, path in enumerate(args.input)]
        report = cross_validate_timing(logs)
        payload = json.dumps(report, indent=2, allow_nan=False)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as file:
            file.write(payload + "\n")
    except (ArithmeticError, OSError, ValueError) as exc:
        p.error(str(exc))

    print(args.output)
    print(f"Validation RMSE ({report['unit']}) by zero-based input index")
    print("train  test   pure_d   pure_rmse   lag_q   tau_ms   lag_rmse")
    for fold in report["folds"]:
        pure, lag = fold["pure_delay"], fold["delay_lag"]
        for j, other in enumerate(fold["validation_indices"]):
            print(f"{fold['train_index']:5} {other:5} {pure['delay_samples']:8} "
                  f"{pure['validation'][j]['rmse']:11.5g} {lag['delay_samples']:7} "
                  f"{lag['tau_ms']:8g} {lag['validation'][j]['rmse']:10.5g}")
    s = report["summary"]
    print(f"Mean RMSE over ordered pairs  pure {s['pure_delay']['mean_rmse']:.6g}  "
          f"lag {s['delay_lag']['mean_rmse']:.6g}  ({report['unit']})")
    print(f"Lag model lower RMSE on {s['lag_wins']}/{s['ordered_pairs']} ordered pairs")
    print("See summary.by_delay for validation errors at each fixed queue length.")


if __name__ == "__main__":
    main()
