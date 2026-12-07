"""Performance metrics."""
from __future__ import annotations

import numpy as np

from .sim import SimResult


def window(r: SimResult, t_from: float) -> np.ndarray:
    return r.t >= t_from


def summarize(r: SimResult, t_from: float = 1.0) -> dict[str, float]:
    """Same columns as the table of the MATLAB study."""
    i = window(r, t_from)
    e = r.theta_deg[i]
    u = r.u[i]
    return {
        "RMS_Error_deg": float(np.sqrt(np.mean(e**2))),
        "Peak_Error_deg": float(np.max(np.abs(e))),
        "RMS_Torque_Nm": float(np.sqrt(np.mean(u**2))),
        "Peak_Torque_Nm": float(np.max(np.abs(u))),
    }
