#!/usr/bin/env python3
"""Replay the synthetic yaw LQR exercise through the native C controller."""
import argparse
import hashlib
import io
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.c_core import Config, Core, Feedback, Reference
from tools.tune_lqr import design_lqr

DT = 0.001
HEADER = "time_s,velocity_rad_s,applied_torque_nm,position_rad,reference_rad"
TOLERANCES = {"velocity_rad_s": 5e-6, "applied_torque_nm": 5e-6, "position_rad": 1e-6}


def number(record, key):
    value = record[key]
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError(f"invalid numeric field {key}")
    return value


def require_fields(record, expected):
    if not isinstance(record, dict):
        raise ValueError("expected a JSON object")
    for name, value in expected.items():
        if record.get(name) != value:
            raise ValueError(f"unexpected {name}, expected {value}")


def load_case(model_dir, design_dir):
    raw = (model_dir / "model.json").read_bytes()
    model = json.loads(raw)
    require_fields(model, {"schema": "yaw-axis.zoh.v1", "scope": "synthetic_only",
                           "dt_s": DT, "input": "applied_torque_nm", "output": "velocity_rad_s",
                           "hold": "zoh[k,k+1)"})
    design = json.loads((design_dir / "design.json").read_bytes())
    trace = (design_dir / "reference.csv").read_bytes()
    require_fields(design, {
        "schema": "yaw-axis.lqr.v1", "scope": "synthetic_only", "dt_s": DT,
        "model_sha256": hashlib.sha256(raw).hexdigest(),
        "reference_sha256": hashlib.sha256(trace).hexdigest(),
        "feedback": "K@(reference-state)", "q": [1600., 1.], "r": 0.2,
        "torque_limit_nm": 3., "torque_slew_nm_s": 100.,
    })
    if any(type(weight) is bool for weight in design["q"]):
        raise ValueError("boolean LQR weights are invalid")
    for name in ("estimation.csv", "validation.csv"):
        if hashlib.sha256((model_dir / name).read_bytes()).hexdigest() != model["logs_sha256"][name]:
            raise ValueError(f"{name}: digest mismatch")
    rmse = number(model, "validation_rmse_rad_s")
    checked = number(design, "validation_rmse_rad_s")
    if not (0 <= rmse <= 0.001 and 0 <= checked <= 0.001 and math.isclose(rmse, checked, abs_tol=1e-11)):
        raise ValueError("validation RMSE inconsistent or above threshold")

    j, b = number(model, "inertia_kg_m2"), number(model, "damping_nm_s_rad")
    if j <= 0 or b <= 0:
        raise ValueError("expected positive inertia and damping")
    computed = design_lqr(j, b, DT, *design["q"], design["r"])
    for name, value in {**computed["gain"], "spectral_radius": computed["spectral_radius"]}.items():
        if not math.isclose(number(design, name), value, rel_tol=1e-8, abs_tol=1e-10):
            raise ValueError(f"{name} differs from independently recomputed LQR")

    stream = io.StringIO(trace.decode("utf-8"))
    if stream.readline().strip() != HEADER:
        raise ValueError("unexpected reference trace columns or units")
    expected = np.loadtxt(stream, delimiter=",", ndmin=2, comments=None)
    if (expected.shape != (801, 5) or not np.isfinite(expected).all()
            or not np.allclose(expected[:, 0], DT * np.arange(801), rtol=0, atol=1e-12)
            or not np.array_equal(expected[:, 4], np.repeat([0., 0.025, -0.025], [1, 400, 400]))):
        raise ValueError("invalid sample count, timing or reference steps")
    return model, design, computed, expected


def replay(model, design, computed, expected, core):
    # Keep the simulation profile's physical limits. Isolate pure state feedback
    # from ESO, integration, filtering and friction feedforward for this exercise.
    profile = json.loads((ROOT / "profiles/dm4310_24v.json").read_bytes())
    require_fields(profile, {"simulation_only": True, "dt_s": DT})
    params = profile["controller"]
    require_fields(params, {key: design[key] for key in ("torque_limit_nm", "torque_slew_nm_s")})
    params.update(inertia_kg_m2=model["inertia_kg_m2"], damping_nm_s_rad=model["damping_nm_s_rad"],
                  k_position=design["k_position"], k_velocity=design["k_velocity"],
                  eso_bandwidth_rad_s=0., eso_gain=0., k_integral=0., coulomb_nm=0.,
                  velocity_error_filter_tau_s=0.)
    controller = core.init(Config(**params))
    a, u = np.array(computed["ad"]), np.array(computed["bd"])[:, 0]
    state = np.zeros(2)
    actual = np.zeros_like(expected)
    limited = {"torque": 0, "slew": 0}
    for k, target in enumerate(expected[:, 4]):
        feedback = Feedback(position_rad=state[0], velocity_rad_s=state[1], valid=True)
        ref = Reference(position_rad=target, valid=True)
        out = core.step(controller, feedback, ref, DT)
        if out.status != (1 if k == 0 else 0):
            raise ValueError(f"unexpected C warmup status at sample {k}")
        actual[k] = k * DT, state[1], out.torque_nm, state[0], target
        limited["torque"] += int(bool(out.flags & 1))
        limited["slew"] += int(bool(out.flags & 2))
        # Close the loop on the native command, never the reference trace.
        state = a @ state + u * out.torque_nm
    if not np.isfinite(actual).all() or actual[0, 2] != 0.:
        raise ValueError("non-finite C replay or nonzero warmup torque")
    if np.max(abs(actual[:, 2])) > design["torque_limit_nm"] + 1e-6:
        raise ValueError("C torque exceeded the exercise limit")
    if np.max(abs(np.diff(actual[:, 2]))) > design["torque_slew_nm_s"] * DT + 1e-6:
        raise ValueError("C torque exceeded the exercise slew limit")
    errors = {}
    for column, (name, tolerance) in enumerate(TOLERANCES.items(), 1):
        errors[name] = float(np.max(np.abs(actual[:, column] - expected[:, column])))
        if errors[name] > tolerance:
            raise ValueError(f"{name}: trace error {errors[name]:.3g} exceeds {tolerance}")
    tail = np.r_[381:401, 781:801]
    tail_error = float(max(abs(actual[tail, 3] - actual[tail, 4])))
    if tail_error > 1e-4:
        raise ValueError("step response did not settle within the exercise tolerance")
    return actual, {"max_abs_error": errors, "max_tail_error_rad": tail_error, "limited_samples": limited}


def check(model_dir, design_dir, output, library=None):
    model, design, computed, expected = load_case(model_dir, design_dir)
    core = Core(library)
    actual, metrics = replay(model, design, computed, expected, core)
    report = {"scope": "synthetic_only", "passed": True, "samples": len(actual),
              "model_sha256": design["model_sha256"], "reference_sha256": design["reference_sha256"],
              "library_sha256": hashlib.sha256(core.path.read_bytes()).hexdigest(),
              "gain": computed["gain"], "spectral_radius": computed["spectral_radius"], **metrics}
    output.mkdir(parents=True, exist_ok=False)
    np.savetxt(output / "actual.csv", actual, header=HEADER, delimiter=",", comments="", fmt="%.17g")
    (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True, help="directory with model.json and both logs")
    parser.add_argument("--design", type=Path, required=True, help="directory with design.json and reference.csv")
    parser.add_argument("--library", type=Path, help="built libyaw_controller.so")
    parser.add_argument("--output", type=Path, required=True, help="new replay directory")
    args = parser.parse_args()
    try:
        report = check(args.model, args.design, args.output, args.library)
    except (ValueError, TypeError, KeyError, OSError, ArithmeticError, RuntimeError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
