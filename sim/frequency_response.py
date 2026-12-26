"""Local discrete Yaw return ratio at the controller/command-queue interface."""
import math

import numpy as np
from scipy.optimize import brentq, minimize_scalar

from sim.analyze_local_dynamics import PREFIX, analytic_map, physical_zoh, spectral_radius

COMMAND = PREFIX.index("last_torque_nm")


def _resolvent(matrix, z, inputs):
    # Keep RHS two-dimensional for both NumPy 1 and 2. Do not expand
    # high-order polynomials around the two DC integrators.
    a = z[..., None, None] * np.eye(len(matrix)) - matrix
    return np.linalg.solve(a, np.broadcast_to(inputs, a.shape[:-1] + (inputs.shape[-1],)))


def crossings(hz, y, evaluate):
    """Refine sign changes in either direction. Include exact grid hits once."""
    hits = list(hz[y == 0])
    for i in np.flatnonzero((y[1:] < 0) != (y[:-1] < 0)):
        if y[i] != 0 and y[i+1] != 0:
            hits.append(brentq(evaluate, hz[i], hz[i+1]))
    return sorted(float(x) for x in hits)


def _peak(hz, magnitude, evaluate):
    i = int(np.argmax(magnitude))
    if i in (0, len(hz)-1):
        return float(magnitude[i]), float(hz[i])
    opt = minimize_scalar(lambda f: -evaluate(f), bounds=(hz[i-1], hz[i+1]),
                          method="bounded", options={"xatol": 1e-9})
    return float(-opt.fun), float(opt.x)


class ReturnRatio:
    """Scalar injection at a discrete command interface with u = c @ state."""

    def __init__(self, dt, closed, command, injection):
        self.dt = dt
        self.closed = closed
        self.rho = spectral_radius(closed)
        self.command = command
        self.injection = injection
        self.feedback = np.outer(injection, command)
        self.opened = closed - self.feedback

    def _z(self, hz):
        f = np.asarray(hz, dtype=float)
        if not np.all(np.isfinite(f) & (f > 0) & (f <= .5 / self.dt)):
            raise ValueError("Frequencies must be in (0, Nyquist]")
        return np.exp(2j * np.pi * self.dt * f)

    def loop(self, hz):
        x = _resolvent(self.opened, self._z(hz), self.injection[:, None])
        return -(x[..., 0] @ self.command)

    def margins(self, points=6001):
        """Only assign stability margins to locally stable closed loops."""
        out = dict(spectral_radius=self.rho, stable=self.rho < 1., gain_crossings=[],
                   negative_real_crossings=[], pm_deg=None, gm_up_db=None, gm_down_db=None,
                   extra_delay_ms=None, ms=None, ms_hz=None, mt=None, mt_hz=None)
        if not out["stable"]:
            return out
        hz = np.geomspace(.001, .5/self.dt, points)
        loop = self.loop(hz)
        for f in crossings(hz, abs(loop)-1, lambda x: abs(self.loop(x))-1):
            pm = float(np.angle(-self.loop(f), deg=True))
            out["gain_crossings"].append(dict(hz=f, pm_deg=pm, delay_ms=(pm % 360)*1000/(360*f)))
        if out["gain_crossings"]:
            out["pm_deg"] = min((p["pm_deg"] for p in out["gain_crossings"]), key=abs)
            out["extra_delay_ms"] = min(p["delay_ms"] for p in out["gain_crossings"])

        # The Nyquist point is real by construction. Include it without
        # counting the same crossing twice due to round-off in exp(j*pi).
        imag = loop.imag.copy()
        imag[-1] = 0.
        for f in crossings(hz, imag, lambda x: self.loop(x).imag):
            re = self.loop(f).real
            if re < 0:
                db = -20*math.log10(-re)
                out["negative_real_crossings"].append(dict(hz=f, gain_db=db))
        gains = [p["gain_db"] for p in out["negative_real_crossings"]]
        out["gm_up_db"] = min((g for g in gains if g > 0), default=None)
        out["gm_down_db"] = max((g for g in gains if g < 0), default=None)
        for db in (out["gm_up_db"], out["gm_down_db"]):
            if db is not None:
                # Check the actual Schur boundary, including other internal modes.
                boundary = self.opened + 10**(db/20)*self.feedback
                if abs(spectral_radius(boundary)-1.) > 1e-6:
                    raise ArithmeticError("Gain crossing inconsistent with closed-loop poles")
        s = 1/(1+loop)
        out["ms"], out["ms_hz"] = _peak(hz, abs(s), lambda f: 1/abs(1+self.loop(f)))
        out["mt"], out["mt_hz"] = _peak(hz, abs(1-s), lambda f: abs(1-1/(1+self.loop(f))))
        return out


class YawLoop(ReturnRatio):
    """Break only the plant input. The ESO retains the *controller's* command."""

    def __init__(self, config, dt, lag, delay, inertia_multiplier=1.):
        if (type(delay) is not int or delay < 0 or
                not all(math.isfinite(x) and x > 0 for x in (dt, lag, inertia_multiplier))):
            raise ValueError("Expected positive dt/lag/inertia and a nonnegative integer delay")
        self.physical = physical_zoh(config.inertia_kg_m2 * inertia_multiplier,
                                     config.damping_nm_s_rad, lag, dt)
        closed, self.inputs = analytic_map(config, dt, self.physical, delay)
        injection = np.zeros(len(closed))
        if delay:
            injection[-1] = 1.
        else:
            injection[:3] = self.physical[1]
        super().__init__(dt, closed, closed[COMMAND], injection)

    def channels(self, hz):
        """Position tracking and command response to position/velocity noise.

        A unit sinusoidal angle is supplied WITH its velocity and acceleration.
        The command stored at k+1 is the output at k, hence the factor z.
        """
        z = self._z(hz)
        response = _resolvent(self.closed, z, self.inputs)
        jw = 2j * np.pi * np.asarray(hz)
        position = response[..., 0, :]
        tracking = position[..., 0] + jw * position[..., 1] + jw**2 * position[..., 2]
        return tracking, z * response[..., COMMAND, 3], z * response[..., COMMAND, 4]

    def channel_metrics(self, points=2001):
        """First -3 dB crossing referenced to unit DC gain, not |T|."""
        if self.rho >= 1.:
            return None
        hz = np.geomspace(.001, .5/self.dt, points)
        ref, pn, vn = self.channels(hz)
        threshold = 10**(-3/20)
        roots = crossings(hz, abs(ref)-threshold, lambda f: abs(self.channels(f)[0])-threshold)
        return dict(tracking_bandwidth_hz=roots[0] if roots else None,
                    tracking_minus3db_crossings_hz=roots,
                    position_noise_peak_nm_per_rad=_peak(hz, abs(pn), lambda f: abs(self.channels(f)[1]))[0],
                    velocity_noise_peak_nm_per_rad_s=_peak(hz, abs(vn), lambda f: abs(self.channels(f)[2]))[0])
