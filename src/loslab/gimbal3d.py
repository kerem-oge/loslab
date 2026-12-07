"""3-axis gimbal model.

The camera (payload) is modeled as a rigid body and the motors apply torque directly
about the camera axes (gimbal frame kinematics are neglected):

    J ω̇ + ω × (J ω) = τ + d − B ω          (Euler equations, camera frame)
    q̇ = ½ q ⊗ [0, ω]                        (attitude as a unit quaternion)

Axes: x = roll (line of sight / boresight), y = pitch, z = yaw.
LOS error = combination of the pitch and yaw angles; roll rotates the image.

Cross-coupling between axes comes from the off-diagonal inertia terms
(asymmetric camera, center-of-mass offset) and the gyroscopic term.
The off-diagonal values are assumptions.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np
from scipy.linalg import expm, solve_continuous_are

from .realism import Realism
from .realistic import joseph_update, van_loan

DEG = math.pi / 180.0


@dataclass(frozen=True)
class Gimbal3Params:
    J: np.ndarray = field(default_factory=lambda: np.array([
        [0.015, 0.002, 0.003],
        [0.002, 0.020, 0.004],
        [0.003, 0.004, 0.018]]))                   # [kg·m²]; off-diagonal: assumption
    b: float = 0.01                                # viscous damping on each axis [N·m·s/rad]
    Q_diag: tuple = (100.0, 100.0, 100.0, 1.0, 1.0, 1.0)
    R_scalar: float = 0.1


def linear_model(p: Gimbal3Params):
    """Small-angle linearization: x = [θ(3), ω(3)]"""
    Ji = np.linalg.inv(p.J)
    A = np.block([[np.zeros((3, 3)), np.eye(3)],
                  [np.zeros((3, 3)), -p.b * Ji]])
    B = np.vstack([np.zeros((3, 3)), Ji])
    return A, B


def lqr_mimo(p: Gimbal3Params) -> np.ndarray:
    """Multi-input LQR designed with the full inertia tensor: K (3×6)."""
    A, B = linear_model(p)
    Q = np.diag(p.Q_diag)
    R = p.R_scalar * np.eye(3)
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def lqr_decentralized(p: Gimbal3Params) -> np.ndarray:
    """Each axis with its own diagonal inertia, ignoring coupling: block-diagonal K."""
    K = np.zeros((3, 6))
    for i in range(3):
        Jii = p.J[i, i]
        A = np.array([[0, 1], [0, -p.b / Jii]])
        B = np.array([[0], [1 / Jii]])
        Q = np.diag([p.Q_diag[i], p.Q_diag[3 + i]])
        R = np.array([[p.R_scalar]])
        Pi = solve_continuous_are(A, B, Q, R)
        ki = np.linalg.solve(R, B.T @ Pi).ravel()
        K[i, i], K[i, 3 + i] = ki
    return K


# ------------------------------------------------------------------ kuaterniyon
def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2,
                     w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2])


def small_angles(q) -> np.ndarray:
    """Small angles [roll, pitch, yaw] (rad) from a unit quaternion: 2·vector part."""
    q = q if q[0] >= 0 else -q
    return 2.0 * q[1:]


# ------------------------------------------------------------------ sensor
class Sensor3:
    def __init__(self, c: Realism, rng):
        self.c, self.rng = c, rng
        self.gyro_sigma = c.gyro_noise_density * math.sqrt(1 / c.Ts) * DEG
        self.bias = rng.choice([-1.0, 1.0], size=3) * c.gyro_bias * DEG

    def measure(self, th, w):
        c, r = self.c, self.rng
        th_m = th + (r.normal(0, c.angle_noise * DEG, 3) if c.angle_noise else 0.0)
        w_m = w + self.bias + (r.normal(0, self.gyro_sigma, 3) if self.gyro_sigma else 0.0)
        if c.gyro_lsb:
            qz = c.gyro_lsb * DEG
            w_m = np.round(w_m / qz) * qz
        return th_m, w_m


# ------------------------------------------------------------------ controllers
class StateFeedback3:
    """u = −K [θ; ω]  (K: 3×6). Used for both centralized (MIMO) and decentralized LQR."""

    def __init__(self, K, name):
        self.K, self.name = np.asarray(K), name

    def reset(self, Ts):
        pass

    def step(self, th, w, u_prev):
        return -self.K @ np.concatenate([th, w])


class PID3:
    """Per-axis PID; P and D from the decentralized LQR gains, plus integral action."""

    def __init__(self, K_dec, wi=3.0, i_clamp=2e-3):
        self.kp = np.diag(K_dec[:, :3])
        self.kd = np.diag(K_dec[:, 3:])
        self.ki = self.kp * wi
        self.i_clamp = i_clamp
        self.name = "PID (per axis)"

    def reset(self, Ts):
        self.Ts, self.I = Ts, np.zeros(3)

    def step(self, th, w, u_prev):
        self.I = np.clip(self.I + th * self.Ts, -self.i_clamp, self.i_clamp)
        return -(self.kp * th + self.ki * self.I + self.kd * w)


class LQG3:
    """MIMO LQR + 9-state Kalman filter: [θ(3), ω(3), gyro bias(3)]."""

    def __init__(self, K, p: Gimbal3Params, c: Realism, dist_sigma=0.02, bias_rw=1e-3):
        self.K, self.p, self.c = np.asarray(K), p, c
        self.dist_sigma, self.bias_rw = dist_sigma, bias_rw
        self.name = "LQG (MIMO)"

    def reset(self, Ts):
        p, c = self.p, self.c
        A6, B6 = linear_model(p)
        A = np.zeros((9, 9))
        A[:6, :6] = A6
        B = np.vstack([B6, np.zeros((3, 3))])
        M = expm(np.block([[A, B], [np.zeros((3, 12))]]) * Ts)
        self.Ad, self.Bd = M[:9, :9], M[:9, 9:]
        G = np.zeros((9, 6))
        G[3:6, :3] = np.linalg.inv(p.J)
        G[6:, 3:] = np.eye(3)
        Qc = np.diag([self.dist_sigma**2] * 3 + [(self.bias_rw * DEG) ** 2] * 3)
        _, Qd = van_loan(A, G, Qc, Ts)
        self.Qd = Qd + np.eye(9) * 1e-14
        s_th = max(c.angle_noise * DEG, 1e-6)
        s_w = max(c.gyro_noise_density * math.sqrt(1 / Ts) * DEG, 1e-5)
        self.R = np.diag([s_th**2] * 3 + [s_w**2] * 3)
        self.H = np.zeros((6, 9))
        self.H[:3, :3] = np.eye(3)
        self.H[3:, 3:6] = np.eye(3)
        self.H[3:, 6:] = np.eye(3)
        self.x = np.zeros(9)
        self.P = np.diag([1e-6] * 3 + [1e-4] * 3 + [(1.0 * DEG) ** 2] * 3)

    def step(self, th, w, u_prev):
        self.x = self.Ad @ self.x + self.Bd @ u_prev
        self.P = self.Ad @ self.P @ self.Ad.T + self.Qd
        S = self.H @ self.P @ self.H.T + self.R
        L = np.linalg.solve(S, self.H @ self.P).T
        self.x = self.x + L @ (np.concatenate([th, w]) - self.H @ self.x)
        self.P = joseph_update(self.P, L, self.H, self.R)
        return -self.K @ self.x[:6]


# ------------------------------------------------------------------ simulation
@dataclass
class Result3:
    t: np.ndarray
    angles_deg: np.ndarray        # (N, 3): roll, pitch, yaw
    u: np.ndarray                 # (N, 3)
    diverged: bool

    def los_rms(self, t_from=1.0) -> float:
        """Line-of-sight error: RMS of the combined pitch and yaw [°]."""
        if self.diverged:
            return math.inf
        i = self.t >= t_from
        e = self.angles_deg[i, 1:]
        return float(np.sqrt(np.mean(np.sum(e**2, axis=1))))

    def roll_rms(self, t_from=1.0) -> float:
        if self.diverged:
            return math.inf
        i = self.t >= t_from
        return float(np.sqrt(np.mean(self.angles_deg[i, 0] ** 2)))


def sine3(amps=(0.02, 0.02, 0.02), freqs=(3.0, 2.0, 1.0)):
    """Per-axis sinusoidal disturbance torque [roll, pitch, yaw]."""
    a, w = np.asarray(amps), 2 * np.pi * np.asarray(freqs)
    return lambda t: a * np.sin(w * t)


def simulate3(p: Gimbal3Params, c: Realism, ctrl, disturbance, t_end=5.0, dt=2e-4,
              seed=0, diverge_deg=30.0) -> Result3:
    rng = np.random.default_rng(seed)
    sensor = Sensor3(c, rng)
    ctrl.reset(c.Ts)
    J, Ji, b = p.J, np.linalg.inv(p.J), p.b

    def f(q, w, u, d):
        wdot = Ji @ (u + d - b * w - np.cross(w, J @ w))
        qdot = 0.5 * _qmul(q, np.array([0.0, *w]))
        return qdot, wdot

    hold = max(1, int(round(c.Ts / dt)))
    n = int(round(t_end / dt)) + 1
    t = np.arange(n) * dt
    ang = np.zeros((n, 3))
    u_log = np.zeros((n, 3))
    q = np.array([1.0, 0, 0, 0])
    w = np.zeros(3)
    buf = deque([np.zeros(3)] * c.delay_steps)
    u_cmd, u_act, u_prev = np.zeros(3), np.zeros(3), np.zeros(3)
    diverged = False

    for k in range(n):
        th = small_angles(q)
        ang[k] = th
        if k % hold == 0:
            th_m, w_m = sensor.measure(th, w)
            u_new = ctrl.step(th_m, w_m, u_prev)
            u_prev = u_new
            buf.append(u_new)
            u_cmd = buf.popleft()
        tgt = u_cmd
        if c.slew is not None:
            du = c.slew * dt
            tgt = np.clip(tgt, u_act - du, u_act + du)
        if c.u_max is not None:
            tgt = np.clip(tgt, -c.u_max, c.u_max)
        u_act = tgt
        u_log[k] = u_act
        if np.any(np.abs(th) > diverge_deg * DEG) or not np.all(np.isfinite(th)):
            diverged = True
            ang[k:] = np.nan
            break
        if k < n - 1:
            d0, dm, d1 = disturbance(t[k]), disturbance(t[k] + dt / 2), disturbance(t[k] + dt)
            k1q, k1w = f(q, w, u_act, d0)
            k2q, k2w = f(q + dt / 2 * k1q, w + dt / 2 * k1w, u_act, dm)
            k3q, k3w = f(q + dt / 2 * k2q, w + dt / 2 * k2w, u_act, dm)
            k4q, k4w = f(q + dt * k3q, w + dt * k3w, u_act, d1)
            q = q + dt / 6 * (k1q + 2 * k2q + 2 * k3q + k4q)
            q /= np.linalg.norm(q)
            w = w + dt / 6 * (k1w + 2 * k2w + 2 * k3w + k4w)

    return Result3(t=t, angles_deg=np.degrees(ang), u=u_log, diverged=diverged)
