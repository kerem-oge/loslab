"""Controllers (continuous-time, used by E1).

All share one interface: u = controller(x, t)
Discrete-time execution is handled by the sampling in sim.py.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_continuous_are

from .params import AxisParams, LQRWeights
from .plant import state_space


def lqr_gain(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Continuous-time LQR gain: K = R^-1 B^T P (same as MATLAB lqr())."""
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def lqi_gain(p: AxisParams, q_int: float, q_th: float, q_w: float, R: float = 0.1) -> np.ndarray:
    """LQR gain with integral action, for the augmented state [∫θ, θ, ω] (1×3)."""
    A = np.array([[0.0, 1.0, 0.0],
                  [0.0, 0.0, 1.0],
                  [0.0, 0.0, -p.b / p.J]])
    B = np.array([[0.0], [0.0], [1.0 / p.J]])
    return lqr_gain(A, B, np.diag([q_int, q_th, q_w]), np.array([[R]])).ravel()


@dataclass
class LQRController:
    K: np.ndarray

    @classmethod
    def design(cls, p: AxisParams, w: LQRWeights | None = None) -> "LQRController":
        w = w or LQRWeights()
        A, B, _, _ = state_space(p)
        return cls(K=lqr_gain(A, B, w.Q, w.R))

    def __call__(self, x: np.ndarray, t: float) -> float:
        return float(-(self.K @ x)[0])

    def reset(self) -> None:
        pass


@dataclass
class PIDController:
    """Parallel PID; derivative taken from the measured rate (derivative on measurement)."""

    kp: float
    ki: float
    kd: float
    _integral: float = 0.0
    _t_prev: float | None = None

    def __call__(self, x: np.ndarray, t: float) -> float:
        theta, omega = x
        if self._t_prev is not None:
            self._integral += theta * (t - self._t_prev)
        self._t_prev = t
        return float(-(self.kp * theta + self.ki * self._integral + self.kd * omega))

    def reset(self) -> None:
        self._integral = 0.0
        self._t_prev = None


@dataclass
class OpenLoop:
    """No control (reference case)."""

    def __call__(self, x: np.ndarray, t: float) -> float:
        return 0.0

    def reset(self) -> None:
        pass
