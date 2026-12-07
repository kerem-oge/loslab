"""LOSLab: line-of-sight (LOS) stabilization simulator for UAV gimbals."""
from .params import AxisParams, LQRWeights, SineDisturbance
from .controllers import LQRController, PIDController, OpenLoop, lqr_gain
from .sim import simulate, sine, SimResult
from .metrics import summarize

__all__ = [
    "AxisParams", "LQRWeights", "SineDisturbance",
    "LQRController", "PIDController", "OpenLoop", "lqr_gain",
    "simulate", "sine", "SimResult", "summarize",
]
__version__ = "0.9.0"
