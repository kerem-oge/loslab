"""Simulation with realism layers.

Runs in the same order as a real embedded system:
    sensor measurement -> discrete controller -> delay buffer -> actuator (saturation, slew)
    -> plant (RK4; friction, cable, flexibility)

Rigid model state: [θ, ω]
Flexible model state: [θm, ωm, θp, ωp]  (m: motor side, p: camera/payload)
The line of sight (LOS) is always the camera-side angle; the sensor is on the camera.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm

from .params import AxisParams
from .realism import Realism

DEG = math.pi / 180.0
_EPS_W = 1e-3  # tanh smoothing for Coulomb friction [rad/s]


# ---------------------------------------------------------------- plant
def _make_deriv(p: AxisParams, c: Realism, base_freq: float, base_motion=None):
    """Friction and cable act on the motion RELATIVE to the body (base).

    Body angular rate: ω_b(t) = A·sin(2π f t)  (A = c.base_rate_amp)
    So in L4, friction and cable are extra disturbance sources that carry
    body motion into the camera.
    """
    J, b, Tc, kc = p.J, p.b, c.coulomb, c.cable_k
    wb_amp = c.base_rate_amp * DEG
    wf = 2 * math.pi * base_freq

    def base(t):
        if base_motion is not None:
            return base_motion(t)
        if not wb_amp:
            return 0.0, 0.0
        return -wb_amp / wf * math.cos(wf * t) + wb_amp / wf, wb_amp * math.sin(wf * t)

    def coupling(th, w, t):
        thb, wb = base(t)
        fr = Tc * math.tanh((w - wb) / _EPS_W) if Tc else 0.0
        return fr + kc * (th - thb)

    if c.flex_freq is None:
        def f(x, u, d, t):
            th, w = x
            return (w, (u + d - b * w - coupling(th, w, t)) / J)
        return f, 2

    Jp = J * c.payload_frac
    Jm = J - Jp
    Jr = Jm * Jp / J
    wn = 2 * math.pi * c.flex_freq
    ks = Jr * wn**2
    cs = 2 * c.flex_zeta * Jr * wn

    def f(x, u, d, t):
        thm, wm, thp, wp = x
        tq = ks * (thm - thp) + cs * (wm - wp)
        return (wm, (u + d - b * wm - coupling(thm, wm, t) - tq) / Jm,
                wp, tq / Jp)
    return f, 4


def _rk4(f, x, u, dist, t, dt):
    d0, dm, d1 = dist(t), dist(t + 0.5 * dt), dist(t + dt)
    tm = t + 0.5 * dt
    k1 = f(x, u, d0, t)
    k2 = f(tuple(xi + 0.5 * dt * ki for xi, ki in zip(x, k1)), u, dm, tm)
    k3 = f(tuple(xi + 0.5 * dt * ki for xi, ki in zip(x, k2)), u, dm, tm)
    k4 = f(tuple(xi + dt * ki for xi, ki in zip(x, k3)), u, d1, t + dt)
    return tuple(xi + dt / 6 * (a + 2 * b_ + 2 * c_ + e)
                 for xi, a, b_, c_, e in zip(x, k1, k2, k3, k4))


# ---------------------------------------------------------------- sensor
class Sensor:
    """Camera-mounted IMU: angle estimate + gyro (returns rad, rad/s)."""

    def __init__(self, c: Realism, rng: np.random.Generator):
        self.c, self.rng = c, rng
        self.gyro_sigma = c.gyro_noise_density * math.sqrt(1.0 / c.Ts) * DEG
        sign = rng.choice([-1.0, 1.0])            # random bias sign
        self.bias = sign * c.gyro_bias * DEG

    def measure(self, th: float, w: float) -> tuple[float, float]:
        c, r = self.c, self.rng
        th_m = th + (r.normal(0, c.angle_noise * DEG) if c.angle_noise else 0.0)
        w_m = w + self.bias + (r.normal(0, self.gyro_sigma) if self.gyro_sigma else 0.0)
        if c.gyro_lsb:
            q = c.gyro_lsb * DEG
            w_m = round(w_m / q) * q
        return th_m, w_m


# ---------------------------------------------------------------- controllers
class DiscreteLQR:
    name = "LQR"

    def __init__(self, K):
        self.K = np.asarray(K).ravel()

    def reset(self, Ts):
        pass

    def step(self, y, u_prev):
        return -(self.K[0] * y[0] + self.K[1] * y[1])


class DiscretePID:
    """PID whose P and D gains equal the LQR gains, plus integral action (with a clamp).

    Note: in the single-axis two-state model, LQR state feedback already is a PD
    controller, so this PID differs from LQR only by its integral action.
    """
    name = "PID"

    def __init__(self, K, wi: float = 3.0, i_clamp: float = 2e-3,
                 u_max: float | None = None):
        K = np.asarray(K).ravel()
        self.kp, self.kd, self.ki = K[0], K[1], K[0] * wi
        self.i_clamp = i_clamp
        self.u_max = u_max

    @classmethod
    def from_gains(cls, kp: float, ki: float, kd: float, i_clamp: float = 2e-3,
                   u_max: float | None = None) -> "DiscretePID":
        """PID with explicit gains, independent of LQR (tuned separately in E7).

        u_max: if given, conditional integration (clamping anti-windup): while the last
        command sits at the torque limit, the integral is not grown in the direction that
        deepens saturation. E2–E4 do not use it."""
        obj = cls([kp, kd], wi=ki / kp, i_clamp=i_clamp, u_max=u_max)
        obj.ki = ki
        return obj

    def reset(self, Ts):
        self.Ts, self.I, self.u_last = Ts, 0.0, 0.0

    def step(self, y, u_prev):
        dI = y[0] * self.Ts
        if self.u_max is not None and abs(self.u_last) >= self.u_max and dI * self.u_last < 0:
            dI = 0.0     # u = −ki·I: with θ>0 and u<0 saturated, growing I deepens saturation
        self.I = min(max(self.I + dI, -self.i_clamp), self.i_clamp)
        self.u_last = -(self.kp * y[0] + self.ki * self.I + self.kd * y[1])
        return self.u_last


class DiscreteLQI:
    """LQR with integral action: state [∫θ dt, θ, ω], u = −K·[∫θ, θ, ω].

    The gain comes from continuous-time LQR on the augmented rigid model
    (loslab.controllers.lqi_gain). The integral uses the same clamp as the PID.
    """
    name = "LQI"

    def __init__(self, K3, i_clamp: float = 2e-3, u_max: float | None = None):
        self.K = np.asarray(K3).ravel()
        self.i_clamp = i_clamp
        self.u_max = u_max

    def reset(self, Ts):
        self.Ts, self.I, self.u_last = Ts, 0.0, 0.0

    def step(self, y, u_prev):
        dI = y[0] * self.Ts
        if self.u_max is not None and abs(self.u_last) >= self.u_max and dI * self.u_last < 0:
            dI = 0.0     # conditional integration (clamping anti-windup), same as PID
        self.I = min(max(self.I + dI, -self.i_clamp), self.i_clamp)
        self.u_last = -(self.K[0] * self.I + self.K[1] * y[0] + self.K[2] * y[1])
        return self.u_last


def van_loan(A, G, Qc, Ts):
    """Exact discretization of continuous process noise (Van Loan, 1978).

    Returns (Ad, Qd) with Qd = ∫₀^Ts e^{Aτ} G Qc Gᵀ e^{Aᵀτ} dτ. The common shortcut
    Qd ≈ G Qc Gᵀ Ts drops the angle terms that the rate noise builds up within one step.
    """
    n = A.shape[0]
    M = np.block([[-A, G @ Qc @ G.T], [np.zeros((n, n)), A.T]]) * Ts
    E = expm(M)
    Ad = E[n:, n:].T
    Qd = Ad @ E[:n, n:]
    return Ad, (Qd + Qd.T) / 2


def joseph_update(P, L, H, R):
    """Covariance update in Joseph form: stays symmetric and positive semi-definite."""
    I_LH = np.eye(P.shape[0]) - L @ H
    P = I_LH @ P @ I_LH.T + L @ R @ L.T
    return (P + P.T) / 2


class DiscreteLQG:
    """LQR + Kalman filter; estimates the gyro bias as a separate state.

    The estimation model is rigid (flexibility, friction and cable are assumed unknown):
        x = [θ, ω, b_gyro],  y = [θ, ω + b_gyro]
    """
    name = "LQG"

    def __init__(self, K, p: AxisParams, c: Realism,
                 dist_sigma: float = 0.02, bias_rw: float = 1e-3):
        self.K = np.asarray(K).ravel()
        self.p, self.c = p, c
        self.dist_sigma, self.bias_rw = dist_sigma, bias_rw

    def reset(self, Ts):
        p, c = self.p, self.c
        A = np.array([[0, 1, 0], [0, -p.b / p.J, 0], [0, 0, 0]], float)
        B = np.array([[0], [1 / p.J], [0]], float)
        M = expm(np.block([[A, B], [np.zeros((1, 4))]]) * Ts)
        self.Ad, self.Bd = M[:3, :3], M[:3, 3:]
        G = np.diag([0.0, 1 / p.J, 1.0])
        Qc = np.diag([0.0, self.dist_sigma**2, (self.bias_rw * DEG) ** 2])
        _, Qd = van_loan(A, G, Qc, Ts)
        self.Qd = Qd + np.eye(3) * 1e-14
        s_th = max(c.angle_noise * DEG, 1e-6)
        s_w = max(c.gyro_noise_density * math.sqrt(1 / Ts) * DEG, 1e-5)
        self.R = np.diag([s_th**2, s_w**2])
        self.H = np.array([[1, 0, 0], [0, 1, 1]], float)
        self.x = np.zeros(3)
        self.P = np.diag([1e-6, 1e-4, (1.0 * DEG) ** 2])

    def step(self, y, u_prev):
        # predict
        self.x = self.Ad @ self.x + self.Bd.ravel() * u_prev
        self.P = self.Ad @ self.P @ self.Ad.T + self.Qd
        # update
        S = self.H @ self.P @ self.H.T + self.R
        L = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + L @ (np.asarray(y) - self.H @ self.x)
        self.P = joseph_update(self.P, L, self.H, self.R)
        return -(self.K[0] * self.x[0] + self.K[1] * self.x[1])


class NotchFiltered:
    """Wrapper that applies a notch filter to the measurements.

    H(s) = (s² + 2ζz·ω·s + ω²) / (s² + 2ζp·ω·s + ω²)
    small ζz -> deep notch; large ζp -> wide notch (tolerant to frequency error,
    but more phase loss at low frequencies).
    Discretized with the prewarped bilinear (Tustin) transform.
    """

    def __init__(self, inner, f0: float, zeta_z: float = 0.05, zeta_p: float = 0.7):
        self.inner, self.f0, self.zz, self.zp = inner, f0, zeta_z, zeta_p
        self.name = f"{inner.name} + notch"

    def reset(self, Ts):
        from scipy.signal import bilinear
        self.inner.reset(Ts)
        if self.f0 >= 0.5 / Ts:
            raise ValueError("Notch frequency must be below the Nyquist frequency.")
        w = 2 * math.pi * self.f0
        wd = 2 / Ts * math.tan(w * Ts / 2)          # prewarp
        b, a = bilinear([1, 2 * self.zz * wd, wd**2], [1, 2 * self.zp * wd, wd**2], fs=1 / Ts)
        self.b, self.a = b / a[0], a / a[0]
        self.z = [[0.0, 0.0], [0.0, 0.0]]

    def _filt(self, i, x):
        b, a, z = self.b, self.a, self.z[i]
        y = b[0] * x + z[0]
        z[0] = b[1] * x - a[1] * y + z[1]
        z[1] = b[2] * x - a[2] * y
        return y

    def step(self, y, u_prev):
        return self.inner.step((self._filt(0, y[0]), self._filt(1, y[1])), u_prev)


# ---------------------------------------------------------------- simulation
@dataclass
class RealResult:
    t: np.ndarray
    los_deg: np.ndarray   # true line-of-sight error [°]
    u: np.ndarray         # applied torque [N*m]
    diverged: bool
    sat_frac: float = 0.0 # fraction of time (t >= 1 s) the torque is saturated

    def u_hf_rms(self, f_cut: float = 50.0, t_from: float = 1.0) -> float:
        """Torque RMS above f_cut: indicator of structural oscillation / chatter."""
        if self.diverged:
            return float("inf")
        i = self.t >= t_from
        u = self.u[i] - self.u[i].mean()
        U = np.fft.rfft(u)
        fr = np.fft.rfftfreq(len(u), self.t[1] - self.t[0])
        U[fr < f_cut] = 0
        return float(np.sqrt(np.mean(np.fft.irfft(U, len(u)) ** 2)))


def simulate_realistic(p: AxisParams, c: Realism, ctrl, disturbance,
                       base_freq: float = 2.0, t_end: float = 5.0, dt: float = 2e-4,
                       seed: int = 0, diverge_deg: float = 30.0,
                       base_motion=None, feed_applied: bool = False) -> RealResult:
    """base_motion: t -> (θ_body, ω_body) [rad, rad/s]; if given, replaces the sinusoidal
    body motion (e.g. a PX4 flight log). Friction and cable act on this motion.

    feed_applied: the controller (for the LQG predict step) receives the mean torque the
    actuator actually delivered during the previous control interval, i.e. after delay,
    slew and saturation (v0.8 passed the delayed, clipped command, ignoring slew). With False (E2–E6) it receives the previously computed command; with delay
    this slightly misleads the LQG model. The fair comparison in E7 uses True."""
    rng = np.random.default_rng(seed)
    f, nx = _make_deriv(p, c, base_freq, base_motion)
    sensor = Sensor(c, rng)
    ctrl.reset(c.Ts)

    hold = max(1, int(round(c.Ts / dt)))
    n = int(round(t_end / dt)) + 1
    t = np.arange(n) * dt
    los = np.zeros(n)
    u_log = np.zeros(n)

    x = (0.0,) * nx
    buf = deque([0.0] * c.delay_steps)
    u_cmd_applied = 0.0      # command after the delay
    u_act = 0.0              # torque the actuator actually delivers
    u_prev_cmd = 0.0
    u_sum, u_cnt = 0.0, 0    # actual torque accumulated since the last control update
    diverged = False

    for k in range(n):
        tk = t[k]
        th, w = (x[0], x[1]) if nx == 2 else (x[2], x[3])
        los[k] = th

        if k % hold == 0:
            y = sensor.measure(th, w)
            if feed_applied:
                # mean torque the actuator actually delivered over the last control
                # interval (after delay, slew and saturation). A real controller gets
                # this by running the known actuator model, or from motor current.
                u_known = u_sum / u_cnt if u_cnt else 0.0
                u_new = ctrl.step(y, u_known)
            else:
                u_new = ctrl.step(y, u_prev_cmd)
            u_prev_cmd = u_new
            buf.append(u_new)
            u_cmd_applied = buf.popleft()

        # actuator: slew + saturation
        target = u_cmd_applied
        if c.slew is not None:
            du = c.slew * dt
            target = min(max(target, u_act - du), u_act + du)
        if c.u_max is not None:
            target = min(max(target, -c.u_max), c.u_max)
        u_act = target
        u_log[k] = u_act
        if k % hold == 0:
            u_sum, u_cnt = 0.0, 0
        u_sum += u_act
        u_cnt += 1

        if abs(th) > diverge_deg * DEG or not math.isfinite(th):
            diverged = True
            los[k:] = np.nan
            break
        if k < n - 1:
            x = _rk4(f, x, u_act, disturbance, tk, dt)

    sat = 0.0
    if c.u_max is not None and not diverged:
        i = t >= 1.0
        sat = float(np.mean(np.abs(u_log[i]) >= c.u_max * 0.999))
    return RealResult(t=t, los_deg=np.degrees(los), u=u_log, diverged=diverged, sat_frac=sat)


def rms_after(r: RealResult, t_from: float = 1.0) -> float:
    if r.diverged:
        return float("inf")
    i = r.t >= t_from
    return float(np.sqrt(np.mean(r.los_deg[i] ** 2)))
