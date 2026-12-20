"""Offline yaw-axis.v1 evidence checks, kept identical in all three checkouts.

Canonical file: system-identification-zero-to-one/scripts/yaw_evidence.py.
Consumers use their own reviewed copy, never code supplied inside a model bundle.
"""
import hashlib
import io
import math

import numpy as np

DT = 0.001
HEADER = "time_s,velocity_rad_s,applied_torque_nm"
MAX_RMSE = 0.001  # rad/s
MIN_RESPONSE = 5 * MAX_RMSE
MIN_INPUT_SEPARATION = 0.01
MIN_SINGULAR_RATIO = 1e-6


def parse_log(data, name):
    stream = io.StringIO(data.decode("utf-8"))
    if stream.readline().strip() != HEADER:
        raise ValueError(f"{name}: expected {HEADER}")
    rows = np.loadtxt(stream, delimiter=",", ndmin=2, comments=None)
    if rows.shape[1] != 3 or len(rows) < 501 or not np.isfinite(rows).all():
        raise ValueError(f"{name}: expected at least 501 finite samples")
    if not np.allclose(rows[:, 0], np.arange(len(rows)) * DT, atol=1e-10, rtol=0):
        raise ValueError(f"{name}: expected consecutive 1 ms samples starting at zero")
    return rows


def check_split(train, check):
    """Compare only the overlapping transitions. Neither terminal torque acts."""
    n = min(len(train), len(check)) - 1
    u, v = train[:n, 2], check[:n, 2]
    scale = max(np.max(np.abs(u)), np.max(np.abs(v)))
    if scale:
        # The ratio of RMS values is unchanged by this overflow-safe scaling.
        x, y = u / scale, v / scale
        if np.linalg.norm(x - y) >= MIN_INPUT_SEPARATION * max(np.linalg.norm(x), np.linalg.norm(y)):
            return
    raise ValueError("validation repeats or nearly repeats training: require distinct torque sequences")


def check_excitation(rows, inertia, damping):
    """Require measurable speed variation and a measurable zero-state response."""
    # Initial speed alone can explain a large decay even with no excitation.
    # Isolate the velocity due to the applied torque using a zero initial state.
    applied = rows[:-1, 2]
    if not np.any(applied):
        raise ValueError("excitation requires a nonzero applied torque")
    z = -damping * DT / inertia
    decay, coefficient = math.exp(z), -math.expm1(z) / damping
    speed = 0.
    forced = np.empty(len(applied))
    for k, torque in enumerate(applied):
        speed = decay * speed + coefficient * torque
        forced[k] = speed
    motion = np.std(rows[1:, 1])
    forced_rms = np.sqrt(np.mean(np.square(forced)))
    if not (math.isfinite(motion) and math.isfinite(forced_rms)
            and min(motion, forced_rms) >= MIN_RESPONSE):
        raise ValueError(f"insufficient excitation: velocity spread and forced RMS must each reach "
                         f"{MIN_RESPONSE} rad/s (got {motion:.6g}, {forced_rms:.6g})")


def verify_training(train, inertia, damping):
    """Independently refit with QR instead of accepting the producer's SVD result."""
    check_excitation(train, inertia, damping)
    q, r = np.linalg.qr(train[:-1, 1:], mode="reduced")
    singular = np.linalg.svd(r, compute_uv=False)
    if singular[0] <= 0 or singular[-1] < MIN_SINGULAR_RATIO * singular[0]:
        raise ValueError("insufficient independent training excitation")
    a, b = np.linalg.solve(r, q.T @ train[1:, 1])
    if not (0 < a < 1 and b > 0):
        raise ValueError("training refit is not a positive dissipative model")
    drag = (1 - a) / b
    fitted_inertia = -drag * DT / math.log(a)
    for key, observed, stated in (("inertia", fitted_inertia, inertia), ("damping", drag, damping)):
        if not math.isclose(observed, stated, rel_tol=1e-7, abs_tol=1e-10):
            raise ValueError(f"training refit {key} differs from declared value")


def verify_logs(folder, model):
    logs = []
    for name in ("estimation.csv", "validation.csv"):
        data = (folder / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != model["logs_sha256"][name]:
            raise ValueError(f"{name}: digest mismatch")
        logs.append(parse_log(data, name))
    train, check = logs
    check_split(train, check)
    j, b = model["inertia_kg_m2"], model["damping_nm_s_rad"]
    verify_training(train, j, b)
    check_excitation(check, j, b)
    return check


def verify_response(check, a, u, declared):
    """Replay the consumer's own ZOH matrices without correcting from measurements."""
    state = np.array([0., check[0, 1]])
    errors = []
    for torque, measured in zip(check[:-1, 2], check[1:, 1]):
        state = a @ state + u[:, 0] * torque
        errors.append(state[1] - measured)
    rmse = float(np.sqrt(np.mean(np.square(errors))))
    if (type(declared) not in (float, int) or not 0 <= declared <= MAX_RMSE
            or not 0 <= rmse <= MAX_RMSE or not math.isclose(declared, rmse, abs_tol=1e-11)):
        raise ValueError("validation free-run RMSE failed or differs from the model")
    return rmse
