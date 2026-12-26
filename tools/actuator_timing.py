"""Read an out-of-run command-to-readback fit strictly as a timing stress hypothesis."""
import json
import math
import re


def load_stress_timing(path, dt, *, axis=None, diagnostics=None):
    """Return the fitted queue count and lag without resampling the queue.

    Pass a dict to retain period diagnostics for an exploratory simulation.
    Callers without a way to report the mismatch still reject it.
    """
    report = json.loads(path.read_text(encoding="utf-8"))
    try:
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("design period must be positive and finite")
        if report["schema"] != "gimbal.offline.v1":
            raise ValueError("unexpected log report schema")
        a, b = report["input"], report["validation"]
        actuator = report["actuator"]
        model = actuator["delay_lag"]
        delay, tau = model["delay_samples"], model["tau_ms"]
        if (a["axis"] not in ("pitch", "yaw") or (axis and a["axis"] != axis)
                or a["axis"] != b["axis"] or a["axis"] != actuator["axis"]
                or a["unit"] not in ("A", "Nm") or a["unit"] != b["unit"]
                or a["unit"] != actuator["unit"] or (a["axis"] == "yaw" and a["unit"] != "Nm")
                or a["signal_sha256"] == b["signal_sha256"] or a["sha256"] == b["sha256"]):
            raise ValueError("need distinct, compatible timing captures")
        for run in (a, b):
            if not all(re.fullmatch("[0-9a-f]{64}", run[k]) for k in ("signal_sha256", "sha256")):
                raise ValueError("invalid capture digest")
            # The capture formats accepted by gimbal_log use 0.5–2 ms intervals.
            period = run["dt_mean_s"]
            if type(period) not in (int, float) or not .0005 - 1e-12 <= period <= .002 + 1e-12:
                raise ValueError("invalid mean sample period in timing report")
        grid = actuator["grid"]
        if (type(delay) is not int or not 0 <= delay <= min(grid["max_delay_samples"], 64)
                or type(tau) not in (int, float) or not math.isfinite(tau)
                or not .5 <= grid["tau_step_ms"] <= tau <= grid["max_tau_ms"]
                or not math.isclose(math.remainder(tau, grid["tau_step_ms"]), 0., abs_tol=1e-10)
                or len(model["validation"]) != 1):
            raise ValueError("invalid timing model")
        for score, capture in ((model["train"], a), (model["validation"][0], b)):
            if (type(score["samples"]) is not int or not 3 <= score["samples"] <= capture["samples"]
                    or type(score["r2"]) not in (int, float) or not 0 < score["r2"] <= 1
                    or not math.isfinite(score["rmse"]) or score["rmse"] < 0):
                raise ValueError("unusable timing fit on training or validation data")
        # Bind the scores to the training optimum, even when an edited
        # (delay, tau) pair still lies on the search grid.
        profile = grid["best_by_delay"]
        if (len(profile) != grid["max_delay_samples"] + 1
                or any(row["delay_samples"] != i or not math.isfinite(row["train_rmse"])
                       for i, row in enumerate(profile))
                or profile[delay]["tau_ms"] != tau
                or profile[delay]["train_rmse"] != model["train"]["rmse"]
                or any(row["train_rmse"] < model["train"]["rmse"] for row in profile)):
            raise ValueError("timing model does not match the training grid optimum")
        if ("validation_rmse" in profile[delay]
                and profile[delay]["validation_rmse"] != [model["validation"][0]["rmse"]]):
            raise ValueError("timing model does not match the held-out score")
    except (IndexError, KeyError, TypeError) as exc:
        raise ValueError("expected a gimbal log report with a separate validation run") from exc
    train, validation = a["dt_mean_s"], b["dt_mean_s"]
    mismatch = any(not .99*dt <= t <= 1.01*dt for t in (train, validation))
    warning = None
    if mismatch:
        warning = ("Mean capture period differs from design by more than 1% "
                   f"(train {train*1000:g} ms, validation {validation*1000:g} ms, design {dt*1000:g} ms). "
                   f"Exploratory only. Keeping the {delay}-sample queue gives "
                   f"{delay*dt*1000:g} ms at the design period versus "
                   f"{delay*train*1000:g} ms in training and {delay*validation*1000:g} ms in validation. "
                   f"The lag stays at {tau:g} ms.")
        if diagnostics is None:
            raise ValueError(warning)
    if diagnostics is not None:
        diagnostics.update(period_mismatch=mismatch, warning=warning,
                           train_dt_s=train, validation_dt_s=validation, design_dt_s=dt,
                           train_delay_ms=delay*train*1000, validation_delay_ms=delay*validation*1000,
                           design_delay_ms=delay*dt*1000)
    return delay, tau
