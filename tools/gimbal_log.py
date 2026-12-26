"""Read two specific 1 kHz gimbal log layouts without operating a device.

The eight-column CSV uses Nm for Yaw and A for Pitch. Its cmd_wire is
post-clamp, before protocol quantization. SYSI v1 stores DM torque in Nm.
Neither feedback estimate establishes actual shaft torque.
"""
import csv
from dataclasses import dataclass, field
from decimal import Decimal
import hashlib
import io
import math
from pathlib import Path
import struct

import numpy as np


SHORT = "idx dt_s t_s theta omega cmd_raw cmd_wire fb_est".split()
SYSI = ("idx t_s dt_s stage tx_ok fb_new fb_status ref_angle_rad cmd_torque_nm "
        "fb_torque_est_nm ins_angle_rad ins_gyro_rad_s fb_omega_rad_s fb_encoder_raw "
        "mos_temp_c rotor_temp_c").split()
REPLAY = ("idx t_s angle_rad velocity_rad_s reference_rad command feedback unit "
          "clipped fb_new feedback_changed stage").split()
HEADER = struct.Struct("<9I4f5I")
SAMPLE = struct.Struct("<H6h2H2B")


@dataclass(frozen=True)
class GimbalLog:
    t_s: np.ndarray
    command: np.ndarray
    feedback: np.ndarray
    angle_rad: np.ndarray
    velocity_rad_s: np.ndarray
    clipped: np.ndarray
    axis: str
    unit: str
    stage: np.ndarray | None = None
    reference_rad: np.ndarray | None = None
    fb_new: np.ndarray | None = None
    quality: dict = field(default_factory=dict)


def _read_header(raw, axis):
    if len(raw) != HEADER.size:
        raise ValueError("expected a 72-byte SYSI header")
    (magic, version, device_axis, state, abort, count, capacity, size, _address,
     yaw, pitch, cap, travel, rx, tx, fail, lo, hi) = HEADER.unpack(raw)
    if (magic, version, size) != (0x53595349, 1, SAMPLE.size) or device_axis != int(axis == "pitch"):
        raise ValueError("unexpected SYSI magic, version, sample size or axis")
    if state != 5 or abort or fail or not 2 <= count <= capacity or tx != count:
        raise ValueError("incomplete, aborted or failed SYSI capture")
    if (not all(map(math.isfinite, (yaw, pitch, cap, travel)))
            or max(abs(yaw), abs(pitch)) > math.pi + 1e-6 or min(cap, travel) <= 0):
        raise ValueError("invalid SYSI origin or limits")
    return dict(count=count, start=yaw if axis == "yaw" else pitch, cap=cap,
                rx=rx, dt_range=(lo, hi))


def _binary(raw, meta):
    if len(raw) != meta["count"] * SAMPLE.size:
        raise ValueError("SYSI buffer length disagrees with sample count")
    dt, ref, cmd, fb, angle, gyro, speed, enc, flags, mos, rotor = np.array(
        list(SAMPLE.iter_unpack(raw)), dtype=np.int64).T
    if np.any(flags >> 10):
        raise ValueError("unexpected reserved SYSI flags")
    dt[0] = 0  # The hardware counter was reset just before the first sample.
    return dict(zip(SYSI, (np.arange(len(dt)), np.cumsum(dt)/1e6, dt/1e6,
                           flags & 15, flags >> 4 & 1, flags >> 5 & 1, flags >> 6 & 15,
                           ref/1e4, cmd/1e3, fb/1e3, angle/1e4, gyro/1e3, speed/1e3,
                           enc, mos, rotor)))


def _csv(raw):
    try:
        reader = csv.reader(io.StringIO(raw.decode("utf-8-sig")), strict=True)
        keys = [key.strip() for key in next(reader, [])]
        if len(set(keys)) != len(keys):
            raise ValueError("duplicate gimbal CSV column")
        matches = [names for names in (SHORT, SYSI) if set(names).issubset(keys)]
        if not matches:
            raise ValueError("missing required axis or SYSI CSV columns")
        if len(matches) > 1:
            raise ValueError("ambiguous gimbal CSV includes both axis and SYSI layouts")
        names = matches[0]
        order = [keys.index(key) for key in names]
        rows = []
        for row in reader:
            if len(row) != len(keys):
                raise ValueError(f"wrong column count on CSV line {reader.line_num}")
            rows.append([row[i] for i in order])
    except csv.Error as exc:
        raise ValueError("malformed gimbal CSV") from exc
    values = np.asarray(rows, dtype=float)
    if len(rows) < 2 or not np.isfinite(values).all():
        raise ValueError("expected complete finite gimbal CSV records")
    fields = dict(zip(names, values.T))
    # Subtract the source clock in decimal so epoch timestamps retain sub-microsecond errors.
    pos = names.index("t_s")
    start = Decimal(rows[0][pos])
    if start:
        fields["t_s"] = np.array([float(Decimal(row[pos]) - start) for row in rows])
    return fields, float(start)


def _sysi_fields(d, axis, meta, start, limit):
    # CSV is a decimal rendering of the packed integers, including any initial counter.
    for key, scale, low, high in (
            ("dt_s", 1e6, 0, 65535), ("fb_encoder_raw", 1, 0, 65535),
            ("mos_temp_c", 1, 0, 255), ("rotor_temp_c", 1, 0, 255),
            ("ref_angle_rad", 1e4, -32768, 32767), ("ins_angle_rad", 1e4, -32768, 32767),
            ("cmd_torque_nm", 1e3, -32768, 32767), ("fb_torque_est_nm", 1e3, -32768, 32767),
            ("ins_gyro_rad_s", 1e3, -32768, 32767), ("fb_omega_rad_s", 1e3, -32768, 32767)):
        x = d[key] * scale
        if (not np.allclose(x, np.rint(x), rtol=0, atol=1e-7)
                or np.rint(x.min()) < low or np.rint(x.max()) > high):
            raise ValueError(f"{key} is incompatible with the SYSI fixed-point layout")
    # The first counter has no preceding observation. Check its encoding but exclude it.
    us = np.rint(d["dt_s"][1:]*1e6)
    time = np.r_[0., np.cumsum(us)] / 1e6
    if not np.allclose(d["t_s"], time, atol=1e-9, rtol=0):
        raise ValueError("SYSI timestamps disagree with accumulated intervals")
    if meta is not None:
        if start is not None or limit is not None:
            raise ValueError("use either a SYSI header or explicit capture metadata")
        start, limit = meta["start"], meta["cap"]
        if (len(d["idx"]) != meta["count"] or d["fb_new"].sum() != meta["rx"]
                or (us.min(), us.max()) != meta["dt_range"]):
            raise ValueError("SYSI sample, receive or timing statistics disagree with header")
    if isinstance(limit, bool) or limit is None or not math.isfinite(limit) or not 0 < limit <= 32.767:
        raise ValueError("SYSI requires the header or a positive torque_limit_nm")
    if axis == "pitch" and start is None:
        raise ValueError("SYSI Pitch requires the header or start_angle_rad for absolute gravity angle")
    if start is not None and (isinstance(start, bool) or not math.isfinite(start) or abs(start) > math.pi + 1e-6):
        raise ValueError("invalid start_angle_rad")
    if np.any(d["tx_ok"] != 1) or np.any(d["fb_status"] != 1):
        raise ValueError("SYSI transmit failure or motor not enabled")
    if not np.isin(d["fb_new"], [0, 1]).all():
        raise ValueError("invalid SYSI fb_new flag")
    stage = d["stage"]
    if not np.isin(stage, [1, 2, 3, 4]).all() or np.any(np.diff(stage) < 0):
        raise ValueError("invalid SYSI stage order")
    if abs(d["ins_angle_rad"][0]) > .0001:
        raise ValueError("expected SYSI INS angle relative to the capture start")
    # Both INS angle and setpoint are relative. On this Pitch rig gyro, motor
    # command and motor readback point opposite to increasing INS angle.
    sign = -1 if axis == "pitch" else 1
    offset = 0. if start is None else start
    cmd = sign*d["cmd_torque_nm"]
    if np.any(abs(cmd) > limit + .0005):
        raise ValueError("command exceeds declared SYSI torque limit")
    return GimbalLog(time, cmd, sign*d["fb_torque_est_nm"], offset+d["ins_angle_rad"],
                     sign*d["ins_gyro_rad_s"], abs(cmd) >= limit - .0005, axis, "Nm",
                     stage.astype(int), offset+d["ref_angle_rad"], d["fb_new"].astype(bool),
                     dict(start_angle_rad=start, torque_limit_nm=limit, motor_sign=sign,
                          gyro_sign=sign, clipping_basis="at command limit within 0.0005 Nm"))


def _quality(log, raw, hdr, layout):
    t, p, w, fb = log.t_s, log.angle_rad, log.velocity_rad_s, log.feedback
    changes = np.flatnonzero(np.diff(fb)) + 1
    even = int(np.count_nonzero(changes % 2 == 0))
    # A repeated *value* can also be produced by quantization or a stationary
    # motor. This pattern is a diagnostic, never a substitute for a frame bit.
    paired = len(changes) >= 4 and even in (0, len(changes))
    dt = np.diff(t)
    rate = np.gradient(p, t)
    corr = None
    if np.std(rate) > 1e-9 and np.std(w) > 1e-9:
        corr = float(np.corrcoef(rate, w)[0, 1])
        if corr < -.5:
            raise ValueError("gyro sign conflicts with the specified axis and log convention")
    warnings = []
    if log.fb_new is None:
        warnings.append("No frame sequence or freshness flag. Numeric changes only.")
    elif not log.fb_new[1:].all():
        warnings.append("Feedback frame flag is clear on one or more later ticks.")
    if paired:
        warnings.append("All feedback value changes fall on one sample parity. Possible two-tick hold.")
    if corr is None or corr < .5:
        warnings.append("Insufficient evidence for agreement of angle and rate.")
    if log.quality["start_angle_rad"] is None:
        warnings.append("Yaw angle and reference remain relative to the initial pose.")
    if log.unit == "A":
        warnings.append("Current units retained. Feedback scaling and torque gain need calibration.")
    if log.quality["torque_limit_nm"] is not None and log.stage is not None:
        warnings.append("At-limit commands are flagged conservatively. Raw demand was not recorded.")
    signals = np.column_stack((t, log.command, fb, p, w)).astype("<f8", copy=False)
    log.quality.update(
        format=layout, axis=log.axis, unit=log.unit, samples=len(t), duration_s=float(t[-1]),
        dt_min_s=float(dt.min()), dt_max_s=float(dt.max()), dt_mean_s=float(dt.mean()),
        angle_frame="absolute" if log.quality["start_angle_rad"] is not None else "relative_to_start",
        angle_velocity_correlation=corr, clipped_count=int(log.clipped.sum()),
        clipped_fraction=float(log.clipped.mean()), feedback_changes=len(changes),
        feedback_changes_even=even, feedback_changes_odd=len(changes)-even,
        two_tick_hold_suspected=paired,
        fb_new_count=None if log.fb_new is None else int(log.fb_new.sum()),
        sha256=hashlib.sha256(raw).hexdigest(), signal_sha256=hashlib.sha256(signals).hexdigest(),
        header_sha256=None if hdr is None else hashlib.sha256(hdr).hexdigest(), warnings=warnings)


def load_log(path, axis, *, header=None, start_angle_rad=None, torque_limit_nm=None):
    """Load one CSV or a SYSI buffer with its separate 72-byte header."""
    if axis not in ("yaw", "pitch"):
        raise ValueError("axis must be yaw or pitch")
    path = Path(path)
    if path.name.lower().startswith(("yaw_", "pitch_")) and not path.name.lower().startswith(axis + "_"):
        raise ValueError("axis conflicts with CSV or buffer name")
    raw = path.read_bytes()
    hdr = None if header is None else Path(header).read_bytes()
    meta = None if hdr is None else _read_header(hdr, axis)
    if path.suffix.lower() == ".bin":
        if not meta:
            raise ValueError("a SYSI buffer requires a header")
        d = _binary(raw, meta)
        layout, start_s = "sysi_v1_bin", 0.
    else:
        d, start_s = _csv(raw)
        layout = "sysi_v1_csv" if "stage" in d else "axis_csv"
    t = d["t_s"]
    dt = np.diff(t)
    idx = d["idx"]
    if idx[0] != int(idx[0]) or not np.all(np.diff(idx) == 1):
        raise ValueError("expected contiguous integer row indices")
    if (("stage" not in d and not 0 <= d["dt_s"][0] <= .002)
            or dt.min() < .0005 - 1e-12 or dt.max() > .002 + 1e-12
            or not np.allclose(dt, d["dt_s"][1:], atol=1e-6, rtol=0)):
        raise ValueError("timestamps inconsistent with dt_s or the 1 kHz capture")
    if "stage" in d:
        log = _sysi_fields(d, axis, meta, start_angle_rad, torque_limit_nm)
    else:
        if any(x is not None for x in (header, start_angle_rad, torque_limit_nm)):
            raise ValueError("capture metadata options apply only to SYSI")
        unit, cap = ("Nm", 8.) if axis == "yaw" else ("A", 3.)
        cmd, wire = d["cmd_raw"], d["cmd_wire"]
        if not np.allclose(wire, np.clip(cmd, -cap, cap), rtol=0, atol=1e-5):
            raise ValueError("cmd_wire disagrees with the axis-specific clamp")
        log = GimbalLog(t, wire, d["fb_est"], d["theta"], d["omega"], abs(cmd-wire) > 1e-4,
                        axis, unit, quality=dict(start_angle_rad=float(d["theta"][0]),
                            torque_limit_nm=cap if unit == "Nm" else None, command_limit=cap,
                            motor_sign=1, gyro_sign=1, clipping_basis="raw vs clamped command"))
    log.quality.update(source_start_idx=int(idx[0]), source_start_s=start_s)
    _quality(log, raw, hdr, layout)
    return log


def export_replay(log, path):
    """Write a new aligned replay CSV. Empty fields denote unavailable observations."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(REPLAY)
        for i, t in enumerate(log.t_s):
            writer.writerow((i, t, log.angle_rad[i], log.velocity_rad_s[i],
                             None if log.reference_rad is None else log.reference_rad[i],
                             log.command[i], log.feedback[i], log.unit, int(log.clipped[i]),
                             None if log.fb_new is None else int(log.fb_new[i]),
                             None if i == 0 else int(log.feedback[i] != log.feedback[i-1]),
                             None if log.stage is None else log.stage[i]))
