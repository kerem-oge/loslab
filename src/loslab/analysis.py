"""Linear stability analysis: gain and phase margins.

A check that is independent of the simulation results: for each controller, the open-loop
gain L(z) formed with the nominal rigid plant, ZOH, sampling, computation delay and notch
filter is computed in discrete time. The loop is broken at the plant input:

    u = C(z) · N(z) · P(z) · z^(−d) · u      =>     L(z) = −C(z) N(z) P(z) z^(−d)

P(z): u -> [θ, ω] (ZOH), N(z): notch (same on each measurement channel), C(z): controller (1×2).
For LQG the steady-state Kalman gain is used.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm, solve_discrete_are
from scipy.signal import bilinear

from .params import AxisParams
from .realistic import van_loan

DEG = math.pi / 180.0


@dataclass
class Margins:
    gm_db: float          # upper gain margin [dB]: smallest margin where the phase crosses −180° with |L| < 1
    pm_deg: float         # smallest phase margin [°]
    f_c: float            # gain-crossover frequency [Hz] (where the smallest phase margin occurs)
    delay_margin_ms: float


def _plant(p: AxisParams, Ts):
    A = np.array([[0.0, 1.0], [0.0, -p.b / p.J]])
    B = np.array([[0.0], [1.0 / p.J]])
    M = expm(np.block([[A, B], [np.zeros((1, 3))]]) * Ts)
    return M[:2, :2], M[:2, 2:]


def _notch(f0, Ts, zz=0.05, zp=1.5):
    w = 2 * math.pi * f0
    wd = 2 / Ts * math.tan(w * Ts / 2)
    b, a = bilinear([1, 2 * zz * wd, wd**2], [1, 2 * zp * wd, wd**2], fs=1 / Ts)
    return b / a[0], a / a[0]


def loop_gain(kind: str, params: dict, p: AxisParams, Ts: float, delay: int,
              f: np.ndarray, notch: bool = True, lqg_noise: dict | None = None) -> np.ndarray:
    """Frequency response L(e^{jωTs}).

    kind: "LQR" (params: K=[kθ,kω]), "PID" (kp, ki, kd), "LQI" (K=[k∫,kθ,kω]),
          "LQG" (K=[kθ,kω], dist_sigma, bias_rw; lqg_noise: s_th, s_w [rad, rad/s])
    """
    Ad, Bd = _plant(p, Ts)
    z = np.exp(1j * 2 * np.pi * f * Ts)
    out = np.empty(len(f), complex)
    if notch:
        nb, na = _notch(150.0, Ts)
    for i, zi in enumerate(z):
        P = np.linalg.solve(zi * np.eye(2) - Ad, Bd).ravel()          # [θ/u, ω/u]
        N = ((nb[0] + nb[1] / zi + nb[2] / zi**2) / (na[0] + na[1] / zi + na[2] / zi**2)) if notch else 1.0
        integ = Ts * zi / (zi - 1)                                    # I_k = I_{k-1} + Ts·θ_k
        if kind == "LQR":
            C = -np.array(params["K"], complex)
        elif kind == "PID":
            C = -np.array([params["kp"] + params["ki"] * integ, params["kd"]], complex)
        elif kind == "LQI":
            k = params["K"]
            C = -np.array([k[1] + k[0] * integ, k[2]], complex)
        elif kind == "LQG":
            C = _lqg_C(params, p, Ts, delay, zi, lqg_noise)
        else:
            raise ValueError(kind)
        out[i] = -(C @ (N * P)) * zi ** (-delay)
    return out


_LQG_CACHE: dict = {}


def _lqg_C(params, p, Ts, delay, zi, noise):
    key = (tuple(params["K"]), params["dist_sigma"], params["bias_rw"], Ts, noise["s_th"], noise["s_w"], p.J)
    if key not in _LQG_CACHE:
        A = np.array([[0, 1, 0], [0, -p.b / p.J, 0], [0, 0, 0]], float)
        B = np.array([[0], [1 / p.J], [0]], float)
        M = expm(np.block([[A, B], [np.zeros((1, 4))]]) * Ts)
        Ad, Bd = M[:3, :3], M[:3, 3:]
        G = np.diag([0.0, 1 / p.J, 1.0])
        _, Qd = van_loan(A, G, np.diag([0.0, params["dist_sigma"] ** 2, (params["bias_rw"] * DEG) ** 2]), Ts)
        Qd = Qd + np.eye(3) * 1e-14
        H = np.array([[1, 0, 0], [0, 1, 1]], float)
        R = np.diag([max(noise["s_th"], 1e-6) ** 2, max(noise["s_w"], 1e-5) ** 2])
        Pp = solve_discrete_are(Ad.T, H.T, Qd, R)                     # prior covariance
        L = Pp @ H.T @ np.linalg.inv(H @ Pp @ H.T + R)
        _LQG_CACHE[key] = (Ad, Bd, H, L)
    Ad, Bd, H, L = _LQG_CACHE[key]
    Kx = np.array([params["K"][0], params["K"][1], 0.0])
    IL = np.eye(3) - L @ H
    Mz = np.linalg.inv(np.eye(3) - IL @ Ad / zi)
    num = Kx @ Mz @ L                                                  # (1×2)
    den = 1 + Kx @ Mz @ IL @ Bd.ravel() * zi ** (-1 - delay)
    return -num / den


def margins(Lg: np.ndarray, f: np.ndarray) -> Margins:
    mag = np.abs(Lg)
    ph = np.degrees(np.unwrap(np.angle(Lg)))
    pms, fcs = [], []
    for i in np.where(np.diff(np.sign(mag - 1)) != 0)[0]:
        a = (1 - mag[i]) / (mag[i + 1] - mag[i])
        phc = ph[i] + a * (ph[i + 1] - ph[i])
        pm = ((phc + 180) % 360 + 360) % 360
        pm = pm - 360 if pm > 180 else pm
        pms.append(pm)
        fcs.append(f[i] + a * (f[i + 1] - f[i]))
    gms = []
    for i in range(len(f) - 1):
        k0, k1 = np.floor((ph[i] + 180) / 360), np.floor((ph[i + 1] + 180) / 360)
        if k0 != k1:
            target = 360 * max(k0, k1) - 180
            a = (target - ph[i]) / (ph[i + 1] - ph[i])
            m = mag[i] + a * (mag[i + 1] - mag[i])
            if m < 1:      # "upper" gain margin only: instability if the gain increases
                gms.append(-20 * math.log10(max(m, 1e-12)))
    if not pms:
        return Margins(min(gms) if gms else math.inf, math.inf, math.nan, math.inf)
    j = int(np.argmin(pms))
    dm = pms[j] / 360 / fcs[j] * 1e3 if pms[j] > 0 else 0.0
    return Margins(min(gms) if gms else math.inf, pms[j], fcs[j], dm)
