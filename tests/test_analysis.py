"""Tests for the linear analysis and the E7 controllers."""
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
