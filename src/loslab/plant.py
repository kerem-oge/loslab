"""Single-axis gimbal plant.

State vector: x = [theta, omega]
    theta : line-of-sight (LOS) angle error [rad]
    omega : angular rate [rad/s]
"""
from __future__ import annotations

import numpy as np

from .params import AxisParams


def state_space(p: AxisParams) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Linear model: x_dot = A x + B u + E d, y = C x"""
    A = np.array([[0.0, 1.0],
                  [0.0, -p.b / p.J]])
    B = np.array([[0.0],
                  [1.0 / p.J]])
    E = B.copy()                      # disturbance torque enters through the same channel as control torque
    C = np.array([[1.0, 0.0]])
    return A, B, E, C


def dynamics(x: np.ndarray, u: float, d: float, p: AxisParams) -> np.ndarray:
    """Continuous-time derivative.

    Realism layers L1+ (saturation, friction, flexibility) live in realistic.py;
    at level L0 this is identical to the linear model.
    """
    theta, omega = x
    omega_dot = (u + d - p.b * omega) / p.J
    return np.array([omega, omega_dot])
