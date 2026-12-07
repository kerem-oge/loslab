"""Core validation tests: pytest"""
import numpy as np
import pytest
from scipy.signal import StateSpace, lsim

from loslab import AxisParams, LQRController, OpenLoop, simulate, sine
from loslab.plant import state_space


P = AxisParams()


def test_lqr_gain_matches_matlab():
    # MATLAB: K = lqr(A,B,diag([100 1]),0.1) -> [31.6228 3.3463]
    K = LQRController.design(P).K.ravel()
    assert K == pytest.approx([31.6228, 3.3463], abs=1e-4)


def test_closed_loop_is_stable():
    A, B, _, _ = state_space(P)
    K = LQRController.design(P).K
    assert np.all(np.linalg.eigvals(A - B @ K).real < 0)


def test_rk4_matches_exact_linear_solution():
    """The RK4 loop must match scipy's exact linear solution."""
    ctrl = LQRController.design(P)
    dist = sine(0.02, 2.0)
    r = simulate(P, ctrl, dist, t_end=3.0, dt=1e-4)

    A, B, E, _ = state_space(P)
    d = np.array([dist(tk) for tk in r.t])
    _, _, x = lsim(StateSpace(A - B @ ctrl.K, E, np.eye(2), np.zeros((2, 1))), d, r.t)
    assert np.max(np.abs(r.x[:, 0] - x[:, 0])) < 1e-6


def test_step_size_convergence():
    """Halving the step must not change the result (convergence)."""
    ctrl = LQRController.design(P)
    a = simulate(P, ctrl, sine(0.02, 5.0), t_end=2.0, dt=2e-4)
    b = simulate(P, ctrl, sine(0.02, 5.0), t_end=2.0, dt=1e-4)
    assert np.max(np.abs(a.x[-1] - b.x[-1])) < 1e-8


def test_energy_without_damping_or_input():
    """Angular rate must be conserved without damping and input."""
    p = AxisParams(J=0.02, b=0.0)
    r = simulate(p, OpenLoop(), lambda t: 0.0, t_end=1.0, dt=1e-3, x0=[0.0, 0.5])
    assert np.allclose(r.x[:, 1], 0.5)


def test_e1_within_tolerance():
    """Difference from MATLAB: peak LOS error < 1%, others < 5%.

    Source of the RMS difference: Simulink's variable-step solver logs output at
    non-uniform time points, and the RMS is taken over those points.
    """
    from experiments.e1_validate_matlab import run

    for row in run():
        tol = 1.0 if row["Metric"] == "Peak_Error_deg" else 5.0
        assert abs(row["Diff_pct"]) < tol, row
