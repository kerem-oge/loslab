"""Gimbal axis parameters.

Default values are taken one-to-one from the earlier MATLAB study
(matlab_ref/gimbal_lqr_disturbance.m). They are illustrative and were not
measured on a real gimbal.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class AxisParams:
    """Single axis: J*theta_dd + b*theta_d = u + d"""

    J: float = 0.02   # equivalent inertia [kg*m^2]
    b: float = 0.01   # viscous damping [N*m*s/rad]


@dataclass(frozen=True)
class LQRWeights:
    Q: np.ndarray = field(default_factory=lambda: np.diag([100.0, 1.0]))
    R: np.ndarray = field(default_factory=lambda: np.array([[0.1]]))


@dataclass(frozen=True)
class SineDisturbance:
    amplitude: float = 0.02   # disturbance torque amplitude [N*m]
    frequency: float = 1.0    # [Hz]
    t_start: float = 0.0      # disturbance start time [s]
