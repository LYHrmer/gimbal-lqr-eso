"""Offline fits for normalized gimbal records. No firmware configuration is written."""
from dataclasses import dataclass
import math

import numpy as np

from tools.gimbal_log import GimbalLog


def _check_log(log):
    n = len(log.t_s)
    if log.axis not in ("yaw", "pitch") or log.unit not in ("Nm", "A"):
        raise ValueError("expected yaw/pitch and Nm/A")
    for field in ("t_s", "command", "feedback", "angle_rad", "velocity_rad_s", "clipped",
                  "stage", "fb_new"):
        values = getattr(log, field)
        if values is None and field in ("stage", "fb_new"):
            continue
        if np.shape(values) != (n,) or not np.isfinite(values).all():
            raise ValueError(f"invalid {field} samples")
    if n < 3 or not np.all(np.diff(log.t_s) > 0):
        raise ValueError("timestamps must be strictly increasing")


def _metrics(measured, predicted):
    mse = float(np.mean((measured - predicted)**2))
    variance = float(np.var(measured))
    return dict(samples=len(measured), rmse=math.sqrt(mse),
                r2=1. - mse / variance if variance > 0. else None)


def _observations(log, max_delay):
    # Every candidate gets the same samples. Preserve missed feedback ticks
    # in the input history and the clock, but never score them as observations.
    valid = np.ones(len(log.t_s), dtype=bool) if log.fb_new is None else log.fb_new.astype(bool)
    observed = np.flatnonzero(valid)
    if len(observed) < 4:
        raise ValueError("insufficient fresh feedback")
    first = int(observed[0])
    score = observed[observed > first + max_delay]
    if len(score) < 3 or np.ptp(log.feedback[score]) == 0 or np.ptp(log.command) == 0:
        raise ValueError("insufficient observations or excitation for delay analysis")
    return first, score


def _correlation(log, score, max_delay):
    y = log.feedback[score]
    y = y - np.mean(y)
    correlations = []
    for lag in range(max_delay + 1):
        u = log.command[score - lag]
        u = u - np.mean(u)
        norm = np.linalg.norm(u) * np.linalg.norm(y)
        if norm > 0:
            correlations.append((float(np.clip(np.dot(u, y) / norm, -1., 1.)), lag))
    if not correlations:
        raise ValueError("command has no variation on the scored support")
    peak, lag = max(correlations, key=lambda item: item[0])
    changes = np.flatnonzero(np.diff(log.feedback)) + 1
    return dict(peak_delay_samples=lag, correlation=peak, samples=len(score),
                median_dt_s=float(np.median(np.diff(log.t_s))),
                median_peak_delay_ms=float(1000 * np.median(log.t_s[score]-log.t_s[score-lag])),
                changes_even_odd=np.bincount(changes % 2, minlength=2).tolist(),
                clipped_samples=int(np.count_nonzero(log.clipped)),
                stale_samples=None if log.fb_new is None else int(np.count_nonzero(~log.fb_new.astype(bool))))


def _lag_grid(log, first, score, delays, taus_ms):
    """One free prediction per (d, tau), seeded once from the first fresh sample.

    The input over [k, k+1) is command[k-d]. Before the start of a recording
    the first command is held. The states are never reset from the scored data.
    """
    prediction = np.full((len(delays), len(taus_ms)), log.feedback[first], dtype=float)
    sse = np.zeros_like(prediction)
    support = np.zeros(len(log.t_s), dtype=bool)
    support[score] = True
    rate = 1000. / taus_ms
    for k in range(first, int(score[-1])):
        alpha = -np.expm1(-(log.t_s[k+1] - log.t_s[k]) * rate)
        held = log.command[np.maximum(k - delays, 0)]
        prediction += alpha * (held[:, None] - prediction)
        if support[k+1]:
            sse += (log.feedback[k+1] - prediction)**2
    return sse


@dataclass
class _TimingScan:
    correlation: dict
    variance: float
    pure_mse: np.ndarray
    lag_mse: np.ndarray

    def score(self, mse):
        return dict(samples=self.correlation["samples"], rmse=math.sqrt(mse),
                    r2=1. - float(mse) / self.variance)


def _timing_scans(logs, max_delay_samples, max_tau_ms, tau_step_ms):
    """Cache errors over the same fixed grid once per recording, regardless of fold count."""
    if (type(max_delay_samples) is not int or max_delay_samples < 0 or
            not all(math.isfinite(v) and v > 0 for v in (max_tau_ms, tau_step_ms)) or
            max_tau_ms < tau_step_ms):
        raise ValueError("invalid delay or time-constant grid")
    if len(logs) < 2 or any(log is None for log in logs):
        raise ValueError("at least one independent validation log is required")
    observations = []
    for i, log in enumerate(logs):
        _check_log(log)
        if log.axis != logs[0].axis or log.unit != logs[0].unit:
            raise ValueError("training and validation axis and unit must match")
        if any(np.array_equal(log.command, prev.command) and
               np.array_equal(log.feedback, prev.feedback) for prev in logs[:i]):
            raise ValueError("duplicate command and feedback signals")
        observations.append(_observations(log, max_delay_samples))

    delays = np.arange(max_delay_samples + 1)
    taus = tau_step_ms * np.arange(1, math.floor(max_tau_ms / tau_step_ms + 1e-12) + 1)
    scans = []
    for log, (first, score) in zip(logs, observations):
        measured = log.feedback[score]
        variance = float(np.var(measured))
        if not variance > 0:
            raise ValueError("insufficient feedback variation")
        pure_mse = np.array([np.mean((measured - log.command[score-d])**2) for d in delays])
        lag_mse = _lag_grid(log, first, score, delays, taus) / len(score)
        scans.append(_TimingScan(_correlation(log, score, max_delay_samples),
                                 variance, pure_mse, lag_mse))
    grid = dict(max_delay_samples=max_delay_samples, max_tau_ms=max_tau_ms, tau_step_ms=tau_step_ms)
    return scans, grid, taus


def _timing_fold(train, scans, grid, taus):
    """The first scan alone chooses both models and each profile time constant."""
    pure = int(np.argmin(scans[0].pure_mse))
    costs = scans[0].lag_mse
    q, j = np.unravel_index(np.argmin(costs), costs.shape)
    delay, tau = int(q), float(taus[j])
    # Retain the best trade-off for every queue length. Several different
    # (delay, lag) pairs can fit the same low-frequency experiment well.
    profile = [dict(delay_samples=i, tau_ms=float(taus[k]), train_rmse=math.sqrt(costs[i, k]),
                    validation_rmse=[math.sqrt(s.lag_mse[i, k]) for s in scans[1:]])
               for i, k in enumerate(np.argmin(costs, axis=1))]
    fixed = [s.score(s.pure_mse[pure]) for s in scans]
    lagged = [s.score(s.lag_mse[q, j]) for s in scans]
    peaks = [s.correlation for s in scans]
    warnings = []
    max_delay_samples = grid["max_delay_samples"]
    if delay == max_delay_samples or j in (0, len(taus) - 1) or pure == max_delay_samples:
        warnings.append("An optimum is at a search boundary. Check the grid and input bandwidth.")
    if any(item["r2"] <= 0 for item in lagged):
        warnings.append("Nonpositive lag-model R². Check polarity, scaling and excitation.")
    if any(item["rmse"] >= ref["rmse"] for item, ref in zip(lagged[1:], fixed[1:])):
        warnings.append("The lag model did not beat pure delay on every validation record.")
    if any(abs(item["median_dt_s"] / peaks[0]["median_dt_s"] - 1) > .05 for item in peaks[1:]):
        warnings.append("Sample periods differ by more than 5%. Delay in samples is held fixed.")
    if any(min(p["changes_even_odd"]) == 0 and sum(p["changes_even_odd"]) >= 4 for p in peaks):
        warnings.append("Readback changes on one sample parity only. Check feedback cadence.")
    return dict(axis=train.axis, unit=train.unit, warnings=warnings,
                scope="Command to motor readback. Correlation lag includes dynamics and sampling.",
                grid=dict(grid, best_by_delay=profile),
                correlation=dict(train=peaks[0], validation=peaks[1:]),
                pure_delay=dict(delay_samples=pure, train=fixed[0], validation=fixed[1:]),
                delay_lag=dict(delay_samples=delay, tau_ms=tau, train=lagged[0], validation=lagged[1:]))


def fit_actuator(train: GimbalLog, validation, *, max_delay_samples=12,
                 max_tau_ms=15., tau_step_ms=.5):
    """Select two unity-gain models using only training RMSE, then freeze both.

    Pure delay predicts y[k] = u[k-d]. The ZOH lag updates y[k+1] from u[k-d].
    The two delays have different indexing conventions. Both use post-clamp
    commands, so command clipping remains in this command-to-readback fit.
    """
    other = list(validation) if isinstance(validation, (list, tuple)) else [validation]
    scans, grid, taus = _timing_scans([train, *other], max_delay_samples, max_tau_ms, tau_step_ms)
    return _timing_fold(train, scans, grid, taus)


def cross_validate_timing(logs, *, max_delay_samples=12, max_tau_ms=15., tau_step_ms=.5):
    """Train on each recording alone. Give each ordered held-out pair equal weight."""
    logs = list(logs)
    scans, grid, taus = _timing_scans(logs, max_delay_samples, max_tau_ms, tau_step_ms)
    folds = []
    for i, log in enumerate(logs):
        others = [k for k in range(len(logs)) if k != i]
        fold = _timing_fold(log, [scans[k] for k in [i, *others]], grid, taus)
        fold.update(train_index=i, validation_indices=others)
        folds.append(fold)

    def errors(model):
        return [score["rmse"] for f in folds for score in f[model]["validation"]]

    def summary(values):
        return dict(mean_rmse=float(np.mean(values)), median_rmse=float(np.median(values)),
                    max_rmse=max(values))

    pure, lagged = errors("pure_delay"), errors("delay_lag")
    by_delay = []
    for d in range(max_delay_samples + 1):
        rows = [f["grid"]["best_by_delay"][d] for f in folds]
        by_delay.append(dict(delay_samples=d, tau_ms_by_train=[r["tau_ms"] for r in rows],
                             **summary([e for r in rows for e in r["validation_rmse"]])))
    return dict(schema="gimbal.timing-cv.v1", axis=logs[0].axis, unit=logs[0].unit,
                scope=("Command to readback. Zero-based input order. Ordered pairs reuse captures. "
                       "Profiles compare queue and lag hypotheses. Shaft timing remains unknown."),
                captures=[log.quality for log in logs], folds=folds,
                summary=dict(ordered_pairs=len(pure), lag_wins=sum(a < b for a, b in zip(lagged, pure)),
                             pure_delay=summary(pure), delay_lag=summary(lagged),
                             by_delay=by_delay))


def _windows(log, mask, shift, width, stride):
    # Window endpoints are both used by trapezoid integration. A shift must
    # never borrow feedback from an adjacent stage group or wrap the array.
    edges = np.diff(np.r_[0, mask.astype(int), 0])
    starts = []
    total = 0
    for lo, hi in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        candidates = np.arange(lo, hi - width, stride)
        total += len(candidates)
        starts.extend(candidates[(candidates - shift >= lo) & (candidates + width - shift < hi)])
    i = np.array(starts, dtype=int)
    before = len(i)
    clips = np.r_[0, np.cumsum(log.clipped.astype(bool))]
    allowed = clips[i + width + 1 + max(0, -shift)] == clips[i - max(0, shift)]
    i = i[allowed]
    unclipped = len(i)
    if log.fb_new is not None:
        stale = np.r_[0, np.cumsum(~log.fb_new.astype(bool))]
        i = i[stale[i + width + 1 - shift] == stale[i - shift]]
    return i, dict(total=total, excluded_shift=total-before, excluded_clipped=before-unclipped,
                   excluded_stale=unclipped-len(i), used=len(i))


def _fit_model(x, y, vx, vy, names, limit):
    norms = np.linalg.norm(x, axis=0)
    safe = np.where(norms > 0., norms, 1.)
    scaled = x / safe
    coefficients, _, rank, singular = np.linalg.lstsq(scaled, y, rcond=None)
    row = dict(rank=int(rank), normalized_condition=None, coefficients=None,
               train=None, validation=None, eligible=False, warnings=[])
    if rank < len(names):
        row["warnings"].append("Rank deficient. The coefficients cannot be separated.")
        return row
    cond = float(singular[0] / singular[-1])
    params = coefficients / safe
    row.update(normalized_condition=cond, coefficients=dict(zip(names, params.tolist())),
               train=_metrics(y, x @ params))
    if len(vy):
        row["validation"] = _metrics(vy, vx @ params)
    if cond > limit:
        row["warnings"].append("Normalized condition exceeds the limit.")
    if params[0] <= 0 or params[1] < 0 or params[2] < 0:
        row["warnings"].append("Nonphysical inertia or drag. Check signs and time alignment.")
    if row["train"]["r2"] is None or row["train"]["r2"] <= 0:
        row["warnings"].append("Insufficient training variation or poor fit.")
    row["eligible"] = not row["warnings"]
    return row


def _pitch_signals(log, shift, angle_offset_rad, vc_rad_s):
    t, w = log.t_s, log.velocity_rad_s
    theta = log.angle_rad + angle_offset_rad
    # Shift only the readback, integrating on the measured motion clock.
    # _windows excludes all intervals affected by out-of-range indices.
    source = np.clip(np.arange(len(t)) - shift, 0, len(t)-1)
    rates = np.column_stack((np.tanh(w / vc_rad_s), np.cos(theta), np.sin(theta),
                             log.feedback[source]))
    areas = (rates[:-1] + rates[1:]) * (.5 * np.diff(t)[:, None])
    integral = np.vstack((np.zeros(4), np.cumsum(areas, axis=0)))
    return np.column_stack((w, theta, integral[:, :3], t, integral[:, 3]))


def fit_pitch(log: GimbalLog, *, validation_log=None, angle_offset_rad=0., torque_shift_samples=0,
              window_samples=40, stride_samples=10, vc_rad_s=.05, condition_limit=100.):
    """Fit integrated single-axis dynamics on stages 2+3, score stage 4 if present.

    The normalized angle plus angle_offset_rad must be in the gravity frame.
    Positive shift pairs motion at k with feedback[k-shift]. In ampere logs
    all coefficients are current-equivalent, without a torque calibration.
    """
    _check_log(log)
    if log.axis != "pitch":
        raise ValueError("gravity model requires a pitch log")
    if (type(torque_shift_samples) is not int or abs(torque_shift_samples) >= len(log.t_s)
            or any(type(v) is not int or v < 1 for v in (window_samples, stride_samples))
            or not math.isfinite(angle_offset_rad) or not math.isfinite(vc_rad_s) or vc_rad_s <= 0
            or not math.isfinite(condition_limit) or condition_limit < 1):
        raise ValueError("invalid pitch fit parameters")
    t = log.t_s
    theta = log.angle_rad + angle_offset_rad
    training = np.ones(len(t), dtype=bool) if log.stage is None else np.isin(log.stage, [2, 3])
    validation = np.zeros(len(t), dtype=bool) if log.stage is None else log.stage == 4
    check = log
    if validation_log is not None:
        check = validation_log
        _check_log(check)
        if (log.stage is not None or check.stage is not None or check.axis != log.axis
                or check.unit != log.unit or np.array_equal(check.feedback, log.feedback)):
            raise ValueError("external Pitch validation needs a distinct compatible unstaged capture")
        validation = np.ones(len(check.t_s), dtype=bool)
    args = torque_shift_samples, window_samples, stride_samples
    train, train_stats = _windows(log, training, *args)
    valid, valid_stats = _windows(check, validation, *args)
    if not len(train):
        raise ValueError("no complete unclipped training windows with fresh feedback")
    signals = _pitch_signals(log, torque_shift_samples, angle_offset_rad, vc_rad_s)
    xy = signals[train + window_samples] - signals[train]
    if check is not log:
        signals = _pitch_signals(check, torque_shift_samples, angle_offset_rad, vc_rad_s)
    vxy = signals[valid + window_samples] - signals[valid]
    names = ("inertia", "damping", "coulomb", "gravity_cos", "gravity_sin", "bias")
    models = {}
    for name, columns in (("with_offset", [0, 1, 2, 3, 4, 5]), ("cos_offset", [0, 1, 2, 3, 5]),
                          ("no_offset", [0, 1, 2, 3, 4]), ("cos_only", [0, 1, 2, 3]),
                          ("constant", [0, 1, 2, 5])):
        models[name] = _fit_model(xy[:, columns], xy[:, -1], vxy[:, columns], vxy[:, -1],
                                  [names[i] for i in columns], condition_limit)
    # Favor a physical sin/cos load; model order is independent of stage 4.
    recommendation = next((k for k in ("no_offset", "cos_only", "constant", "with_offset",
                                        "cos_offset") if models[k]["eligible"]), None)
    warnings = []
    if not models["with_offset"]["eligible"]:
        warnings.append("The full model is unreliable. Check simpler bases and gravity zero.")
    if recommendation is None:
        warnings.append("No eligible model. Check excitation, timing, signs and load calibration.")
    if len(valid) < 2:
        warnings.append("Insufficient independent windows to assess prediction.")
    elif recommendation:
        r2 = models[recommendation]["validation"]["r2"]
        if r2 is None or r2 <= 0:
            warnings.append("The training candidate failed independent validation.")
    elif recommendation:
        r2 = models[recommendation]["validation"]["r2"]
        if r2 is None or r2 <= 0:
            warnings.append("The training candidate did not predict the validation record.")
    if log.unit == "A":
        warnings.append("Coefficients remain in current units. Torque scaling is required.")
    return dict(axis=log.axis, unit=log.unit, angle_offset_rad=angle_offset_rad,
                validation_source="external" if check is not log else "stage_4" if log.stage is not None else None,
                scope="Training-only model suggestion. Errors measure integrated readback residuals.",
                angle_range_deg=np.rad2deg([theta.min(), theta.max()]).tolist(),
                torque_shift_samples=torque_shift_samples, window_samples=window_samples,
                stride_samples=stride_samples, vc_rad_s=vc_rad_s, condition_limit=condition_limit,
                training_windows=train_stats, validation_windows=valid_stats, models=models,
                error_unit=log.unit + "*s", recommendation=recommendation, warnings=warnings)
