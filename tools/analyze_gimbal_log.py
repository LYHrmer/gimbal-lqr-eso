#!/usr/bin/env python3
"""Analyze one offline gimbal capture, optionally validating timing or comparing tracking."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))

from tools.gimbal_fit import fit_actuator, fit_pitch
from tools.gimbal_log import export_replay, load_log


def rms(samples):
    return float(np.sqrt(np.mean(np.square(samples))))


def compare_tracking(a, b):
    """Compare recorded trials without shifting either response or assuming a control law."""
    if (a.reference_rad is None or b.reference_rad is None or a.axis != b.axis or a.unit != b.unit
            or a.quality["torque_limit_nm"] != b.quality["torque_limit_nm"]
            or a.quality["sha256"] == b.quality["sha256"]
            or all(np.array_equal(getattr(a, f), getattr(b, f))
                   for f in ("command", "feedback", "velocity_rad_s"))
            or not np.array_equal(a.stage, b.stage)
            or not np.allclose(a.t_s, b.t_s, rtol=0, atol=.0005)):
        raise ValueError("comparison needs distinct SYSI trials with matching timing, axis, stages and limits")

    def reference(log):
        if log.axis == "pitch":
            return log.reference_rad  # Gravity depends on absolute angle.
        return log.reference_rad - (log.quality["start_angle_rad"] or 0.)

    if not np.allclose(reference(a), reference(b), rtol=0, atol=1e-8):
        raise ValueError("reference trajectories differ")

    def stats(log):
        err = np.degrees(log.reference_rad - log.angle_rad)
        u = log.command
        validation = log.stage == 4
        return dict(angle_rmse_deg=rms(err), peak_error_deg=float(max(abs(err))),
                    validation_rmse_deg=rms(err[validation]) if validation.any() else None,
                    command_rms_nm=rms(u), increment_rms_nm=rms(np.diff(u)),
                    clipped_count=int(log.clipped.sum()),
                    near_limit_count=int(sum(abs(u) >= log.quality["torque_limit_nm"]-.01)))

    base, other = stats(a), stats(b)
    change = {k: 100*(other[k]/v-1) if v else None for k, v in base.items()}
    return dict(baseline=base, candidate=other, change_percent=change,
                max_time_difference_s=float(max(abs(a.t_s-b.t_s))),
                tracking_regressed=other["angle_rmse_deg"] > base["angle_rmse_deg"],
                scope="Reference matched (relative Yaw, absolute Pitch). No time shift or causal attribution.")


def write_replay(directory, key, log, name):
    export_replay(log, directory / (key + ".csv"))
    template = Path(__file__).with_name("gimbal_replay.html").read_text(encoding="utf-8")
    payload = dict(name=name, quality=log.quality)
    for field in ("t_s", "command", "feedback", "angle_rad", "velocity_rad_s",
                  "reference_rad", "fb_new", "stage", "clipped"):
        values = getattr(log, field)
        payload[field] = None if values is None else values.tolist()
    encoded = json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    (directory / (key + ".html")).write_text(template.replace("/*CAPTURE*/null", encoded),
                                             encoding="utf-8")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--axis", required=True, choices=["yaw", "pitch"])
    p.add_argument("--input", type=Path, required=True, help="axis CSV, SYSI CSV or SYSI buffer")
    group = p.add_mutually_exclusive_group()
    group.add_argument("--validation", type=Path, help="separate log for frozen actuator fit")
    group.add_argument("--compare", type=Path, help="paired SYSI log with the same reference")
    for prefix in ("", "second-"):
        p.add_argument("--"+prefix+"header", type=Path, help="corresponding 72-byte SYSI header")
        p.add_argument("--"+prefix+"start-angle-rad", type=float)
        p.add_argument("--"+prefix+"torque-limit-nm", type=float)
    p.add_argument("--torque-shift-samples", type=int, default=0,
                   help="Pitch regression only. Positive selects earlier readback")
    p.add_argument("--replay", action="store_true", help="save local CSV and interactive HTML per log")
    p.add_argument("--output", type=Path, required=True, help="new directory for local results")
    args = p.parse_args()
    second = args.validation or args.compare
    if not second and any(x is not None for x in (
            args.second_header, args.second_start_angle_rad, args.second_torque_limit_nm)):
        p.error("second capture metadata requires --compare or --validation")
    if args.torque_shift_samples and args.axis != "pitch":
        p.error("torque shift applies only to Pitch")
    if (ROOT / "profiles") in args.output.resolve().parents or args.output.exists():
        p.error("choose a new directory outside profiles")
    try:
        a = load_log(args.input, args.axis, header=args.header,
                     start_angle_rad=args.start_angle_rad, torque_limit_nm=args.torque_limit_nm)
        report = dict(schema="gimbal.offline.v1", input=a.quality,
                      scope="Offline diagnostics only. Feedback is a readback, not calibrated shaft torque.")
        if second:
            b = load_log(second, args.axis, header=args.second_header,
                         start_angle_rad=args.second_start_angle_rad, torque_limit_nm=args.second_torque_limit_nm)
            if args.validation:
                report.update(validation=b.quality, actuator=fit_actuator(a, b))
            else:
                report.update(candidate=b.quality, tracking=compare_tracking(a, b))
        if args.axis == "pitch":
            if abs(args.torque_shift_samples) >= len(a.t_s):
                raise ValueError("Pitch shift exceeds record length")
            try:
                external = b if args.validation and a.stage is None else None
                report["pitch"] = fit_pitch(a, validation_log=external,
                                            torque_shift_samples=args.torque_shift_samples)
            except ValueError as exc:
                # A fully clipped capture can still diagnose saturation and readback timing.
                report["pitch"] = dict(recommendation=None, models={}, warnings=[str(exc)])
        payload = json.dumps(report, indent=2, allow_nan=False)
        args.output.mkdir(mode=0o700, parents=True)
        if args.replay:
            write_replay(args.output, "input", a, args.input.name)
            if second:
                write_replay(args.output, "validation" if args.validation else "candidate", b, second.name)
        (args.output / "report.json").write_text(payload+"\n", encoding="utf-8")
    except (ArithmeticError, OSError, ValueError, np.linalg.LinAlgError) as exc:
        p.error(str(exc))
    print(args.output / "report.json")
    print(json.dumps({key: value for key, value in report.items() if key != "pitch"}, indent=2))
    if "pitch" in report:
        print("Pitch candidate:", report["pitch"]["recommendation"])
        for warning in report["pitch"]["warnings"]:
            print(warning)


if __name__ == "__main__":
    main()
