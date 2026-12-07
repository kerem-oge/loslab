"""Tests for the linear analysis and the E7 controllers."""
from dataclasses import replace

import numpy as np
import pytest

from loslab import AxisParams, LQRController, sine
from loslab.analysis import loop_gain, margins
from loslab.controllers import lqi_gain
from loslab.realism import level
from loslab.realistic import DiscreteLQI, DiscretePID, rms_after, simulate_realistic

P = AxisParams()
K = LQRController.design(P).K.ravel()


def test_lqr_classical_margin_guarantee():
    """Near-continuous LQR (0.1 ms, no delay): phase margin ≥ 60°, infinite gain margin."""
    f = np.logspace(-1, np.log10(0.49 / 1e-4), 4000)
    m = margins(loop_gain("LQR", {"K": K}, P, 1e-4, 0, f, notch=False), f)
    assert m.pm_deg >= 60 and np.isinf(m.gm_db)


def test_margins_shrink_with_delay():
    pm = []
    for Ts, d in ((1e-3, 0), (2e-3, 1), (2e-3, 2)):
        f = np.logspace(-1, np.log10(0.499 / Ts), 3000)
        pm.append(margins(loop_gain("LQR", {"K": K}, P, Ts, d, f), f).pm_deg)
    assert pm[0] > pm[1] > pm[2] > 0


def test_loop_gain_matches_simulation_crossover():
    """A delay that the linear analysis finds unstable must also diverge in simulation."""
    from dataclasses import replace
    from loslab.realistic import DiscreteLQR
    Ts, d = 2e-3, 6
    f = np.logspace(-1, np.log10(0.499 / Ts), 3000)
    assert margins(loop_gain("LQR", {"K": K}, P, Ts, d, f), f).pm_deg < 0
    c = replace(level(0), Ts=Ts, delay_steps=d)
    r = simulate_realistic(P, c, DiscreteLQR(K), sine(0.02, 2.0), t_end=3.0)
    assert r.diverged


def test_pid_from_gains_matches_lqr_derived():
    a = DiscretePID(K, wi=3.0)
    b = DiscretePID.from_gains(K[0], 3 * K[0], K[1])
    assert (a.kp, a.ki, a.kd) == pytest.approx((b.kp, b.ki, b.kd))


def test_lqi_removes_gyro_bias_offset():
    """Integral action largely removes the constant offset caused by gyro bias, compared with LQR."""
    from loslab.realism import single_layer
    from loslab.realistic import DiscreteLQR
    c = single_layer("L2 IMU errors")
    lqr = rms_after(simulate_realistic(P, c, DiscreteLQR(K), sine(0.02, 2.0), t_end=6.0))
    lqi = rms_after(simulate_realistic(P, c, DiscreteLQI(lqi_gain(P, 1000, 100, 1)),
                                       sine(0.02, 2.0), t_end=6.0))
    assert lqi < 0.5 * lqr


def test_conditional_integration_limits_windup():
    """Under saturation, conditional integration limits integrator windup."""
    from dataclasses import replace
    from loslab.realism import level
    c = replace(level(1), u_max=0.01, slew=None)          # weak motor that cannot cover the disturbance
    plain = DiscretePID.from_gains(K[0], 1500.0, K[1])
    aw = DiscretePID.from_gains(K[0], 1500.0, K[1], u_max=0.01)
    for ctl in (plain, aw):
        simulate_realistic(P, c, ctl, sine(0.02, 1.0), t_end=3.0)
    assert abs(aw.I) <= abs(plain.I) + 1e-12


def test_van_loan_matches_fine_euler_sum():
    """Exact process-noise discretization equals a fine Riemann sum of the integral."""
    from scipy.linalg import expm
    from loslab.realistic import van_loan
    p = AxisParams()
    A = np.array([[0, 1, 0], [0, -p.b / p.J, 0], [0, 0, 0]], float)
    G = np.diag([0.0, 1 / p.J, 1.0])
    Qc = np.diag([0.0, 0.02**2, 1e-10])
    Ts, n = 2e-3, 4000
    _, Qd = van_loan(A, G, Qc, Ts)
    taus = (np.arange(n) + 0.5) * Ts / n
    ref = sum(expm(A * t) @ G @ Qc @ G.T @ expm(A * t).T for t in taus) * Ts / n
    assert np.allclose(Qd, ref, rtol=1e-6, atol=1e-18)
    assert Qd[0, 0] > 0          # the shortcut G·Qc·Gᵀ·Ts would give 0 here


def test_lqg_covariance_stays_symmetric_psd():
    from loslab.realistic import DiscreteLQG
    from loslab.realism import level
    p, c = AxisParams(), level(3)
    lqg = DiscreteLQG([31.6, 3.35], p, c)
    lqg.reset(c.Ts)
    rng = np.random.default_rng(0)
    for _ in range(20000):
        lqg.step(rng.normal(0, 1e-4, 2), 0.0)
    assert np.allclose(lqg.P, lqg.P.T, atol=0)
    assert np.linalg.eigvalsh(lqg.P).min() > 0


def test_feed_applied_sees_slew_limited_torque():
    """With feed_applied, the LQG is told the torque the actuator really delivered."""
    from loslab.realistic import simulate_realistic
    from loslab.realism import level
    seen = []

    class Probe:
        name = "probe"
        def reset(self, Ts): self.k = 0
        def step(self, y, u_prev):
            seen.append(u_prev); self.k += 1
            return 0.025 if self.k % 2 else -0.025      # bang-bang: slew can't follow

    c = replace(level(3), delay_steps=0)
    simulate_realistic(AxisParams(), c, Probe(), lambda t: 0.0, t_end=0.05, feed_applied=True)
    assert max(abs(u) for u in seen[2:]) < 0.02          # commanded ±25 mN·m never reached
