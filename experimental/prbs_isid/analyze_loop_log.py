"""Estimate a single-axis return ratio from a periodic closed-loop injection log."""
import argparse
import csv
import hashlib
import io
import json
from pathlib import Path

import numpy as np

HEADER = ("time_s", "injection_nm", "controller_nm", "queue_input_nm", "limited", "valid")
DEFAULT_BINS = (5, 8, 10, 11, 12, 13, 14, 15, 16, 18, 20, 25, 30, 40, 60, 80)
MIN_COHERENCE = 0.8
MAX_BRACKET_HZ = 2.0


def spectral_line(d, u, v, hz, floor):
    """Inputs are complex, RMS-normalized DFT coefficients, one per period."""
    powers = np.mean(np.abs([d, u, v])**2, axis=1)
    sd = np.array([np.mean(d.conj()*y) for y in (u, v)])
    products = powers[0]*powers[1:]
    coherence = np.divide(abs(sd)**2, products, out=np.zeros(2), where=products > 0)
    coherent_rms = abs(sd)/np.sqrt(powers[0]) if powers[0] else np.zeros(2)
    reasons = []
    if min(abs(d)) < floor:
        reasons.append("weak_injection")
    for i, signal in enumerate(("controller", "queue_input")):
        if coherent_rms[i] < floor:
            reasons.append("weak_" + signal)
        if coherence[i] < MIN_COHERENCE:
            reasons.append("low_coherence_" + signal)
    row = dict(hz=hz, injection_rms_nm=float(np.sqrt(powers[0])),
               controller_coherence=float(min(1., coherence[0])),
               queue_input_coherence=float(min(1., coherence[1])),
               rejected=reasons, loop_db=None, phase_deg=None)
    if not reasons:
        # ESO keeps u, and v = u + d enters the plant. Negative feedback u = -L v.
        loop = -sd[0]/sd[1]
        row.update(loop_db=float(20*np.log10(abs(loop))), phase_deg=float(np.angle(loop, deg=True)))
    return row


def analyze(raw, min_rms_nm, sample_hz=1000., period_samples=1000, bins=DEFAULT_BINS):
    """Only bracket crossings between nearby accepted lines on an exact DFT grid."""
    if not np.isfinite([sample_hz, min_rms_nm]).all() or min(sample_hz, min_rms_nm) <= 0:
        raise ValueError("sample rate and RMS floor must be finite and positive")
    if type(period_samples) is not int or period_samples < 3:
        raise ValueError("invalid period length")
    if (not bins or any(type(i) is not int or not 0 < 2*i < period_samples for i in bins)
            or list(bins) != sorted(set(bins))):
        raise ValueError("use strictly increasing integer bins between DC and Nyquist")
    reader = csv.reader(io.StringIO(raw.decode("utf-8-sig")), strict=True)
    if tuple(next(reader, [])) != HEADER:
        raise ValueError("expected CSV header " + ",".join(HEADER))
    log = np.asarray(list(reader), dtype=float)
    if log.ndim != 2 or log.shape[1] != len(HEADER) or not np.isfinite(log).all():
        raise ValueError("expected six finite numbers per row")
    periods, remainder = divmod(len(log), period_samples)
    if remainder or periods < 4:
        raise ValueError("need at least four complete steady-state periods")
    t, d, u, v, limited, valid = log.T
    if np.any(limited != 0) or np.any(valid != 1):
        raise ValueError("limited or invalid sample, cannot use this record")
    if np.max(abs((t-t[0])*sample_hz-np.arange(len(t)))) > .001:
        raise ValueError("timestamps are not on the declared uniform sample grid")
    tolerance = min(1e-6, .1*min_rms_nm)
    if np.max(abs(v-(u+d))) > tolerance:
        raise ValueError("queue_input_nm must equal controller_nm + injection_nm on the same tick")
    blocks = log[:, 1:4].reshape(periods, period_samples, 3)
    if np.max(abs(blocks[:, :, 0]-blocks[0, :, 0])) > tolerance:
        raise ValueError("injection does not repeat at the declared period")
    # Complete cycles use a rectangular window so adjacent excited bins stay separate.
    centered = blocks-blocks.mean(axis=1, keepdims=True)
    coeffs = np.fft.rfft(centered, axis=1)*(np.sqrt(2.)/period_samples)
    rows = [spectral_line(*coeffs[:, k, :].T, k*sample_hz/period_samples, min_rms_nm)
            for k in bins]
    brackets = []
    previous = None
    for row in rows:
        if row["rejected"]:
            previous = None
        elif abs(row["loop_db"]) > 1e-9:
            if (previous and row["hz"]-previous["hz"] <= MAX_BRACKET_HZ
                    and previous["loop_db"]*row["loop_db"] < 0):
                brackets.append([previous["hz"], row["hz"]])
            previous = row
    return dict(scope="periodic injection after controller history and before command delay",
                log_sha256=hashlib.sha256(raw).hexdigest(), sample_hz=sample_hz,
                period_samples=period_samples, periods=periods, min_rms_nm=min_rms_nm,
                min_coherence=MIN_COHERENCE, max_bracket_hz=MAX_BRACKET_HZ,
                gain_crossover_brackets_hz=brackets, lines=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--min-rms-nm", required=True, type=float, help="per-tone signal floor")
    parser.add_argument("--sample-hz", type=float, default=1000.)
    parser.add_argument("--period-samples", type=int, default=1000)
    parser.add_argument("--bins", type=int, nargs="+", default=DEFAULT_BINS, help="positive DFT indices")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.output.resolve() == args.log.resolve():
            raise ValueError("report must not overwrite the input CSV")
        with np.errstate(over="raise", invalid="raise", divide="raise"):
            report = analyze(args.log.read_bytes(), args.min_rms_nm, args.sample_hz,
                             args.period_samples, args.bins)
        payload = json.dumps(report, indent=2, allow_nan=False)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(payload+"\n", encoding="utf-8")
    except (ValueError, OSError, csv.Error, ArithmeticError) as exc:
        parser.error(str(exc))
    brackets = report["gain_crossover_brackets_hz"]
    print("Gain crossover brackets (Hz):", brackets or "unresolved")
    return 0 if brackets else 1


if __name__ == "__main__":
    raise SystemExit(main())
