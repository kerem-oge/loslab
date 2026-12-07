"""Fixed-step simulation loop (continuous-time controllers, E1).

- The plant is integrated with RK4.
- The controller runs either continuously (Ts=None) or in discrete time with
  sample period Ts; in discrete mode the command is held until the next sample
  (zero-order hold, ZOH).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np

from .params import AxisParams
from .plant import dynamics


@dataclass
class SimResult:
    t: np.ndarray
    x: np.ndarray      # (N, 2) -> theta [rad], omega [rad/s]
    u: np.ndarray      # control torque [N*m]
    d: np.ndarray      # disturbance torque [N*m]

    @property
    def theta_deg(self) -> np.ndarray:
        return np.degrees(self.x[:, 0])


def simulate(
    p: AxisParams,
    controller: Callable[[np.ndarray, float], float],
    disturbance: Callable[[float], float],
    t_end: float = 10.0,
    dt: float = 1e-3,
    Ts: float | None = None,
    x0: np.ndarray | None = None,
) -> SimResult:
    if hasattr(controller, "reset"):
        controller.reset()

    n = int(round(t_end / dt)) + 1
    t = np.arange(n) * dt
    x = np.zeros((n, 2))
    u = np.zeros(n)
    d = np.zeros(n)
    x[0] = np.zeros(2) if x0 is None else np.asarray(x0, dtype=float)

    continuous = Ts is None
    hold_steps = 1 if continuous else max(1, int(round(Ts / dt)))
    u_hold = 0.0

    def f(xk: np.ndarray, tk: float) -> np.ndarray:
        uk = controller(xk, tk) if continuous else u_hold
        return dynamics(xk, uk, disturbance(tk), p)

    for k in range(n - 1):
        tk, xk = t[k], x[k]
        if not continuous and k % hold_steps == 0:
            u_hold = controller(xk, tk)
        u[k] = controller(xk, tk) if continuous else u_hold
        d[k] = disturbance(tk)

        k1 = f(xk, tk)
        k2 = f(xk + 0.5 * dt * k1, tk + 0.5 * dt)
        k3 = f(xk + 0.5 * dt * k2, tk + 0.5 * dt)
        k4 = f(xk + dt * k3, tk + dt)
        x[k + 1] = xk + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)

    u[-1] = controller(x[-1], t[-1]) if continuous else u_hold
    d[-1] = disturbance(t[-1])
    return SimResult(t=t, x=x, u=u, d=d)


def sine(amplitude: float, frequency: float, t_start: float = 0.0) -> Callable[[float], float]:
    w = 2.0 * np.pi * frequency
    return lambda tk: amplitude * np.sin(w * tk) if tk >= t_start else 0.0
