"""Tests for the simulation with realism layers."""
import math

import numpy as np
import pytest

from loslab import AxisParams, LQRController, sine
from loslab.realism import level, single_layer
from loslab.realistic import (DEG, DiscreteLQG, DiscreteLQR, DiscretePID,
                              rms_after, simulate_realistic)

P = AxisParams()
K = LQRController.design(P).K
D = sine(0.02, 2.0)


def test_L0_matches_continuous_e1():
    """1 kHz discrete LQR must be very close to the continuous-time E1 result (0.01592°)."""
    r = simulate_realistic(P, level(0), DiscreteLQR(K), D, t_end=10.0)
    assert rms_after(r) == pytest.approx(0.01592, rel=0.02)


def test_lqg_estimates_gyro_bias():
    c = single_layer("L2 IMU errors")
    ctrl = DiscreteLQG(K, P, c)
    simulate_realistic(P, c, ctrl, D, seed=3)
    assert abs(ctrl.x[2]) == pytest.approx(c.gyro_bias * DEG, rel=0.2)


def test_gyro_bias_hurts_lqr_but_not_pid_or_lqg():
    c = single_layer("L2 IMU errors")
    lqr = rms_after(simulate_realistic(P, c, DiscreteLQR(K), D))
    pid = rms_after(simulate_realistic(P, c, DiscretePID(K), D))
    lqg = rms_after(simulate_realistic(P, c, DiscreteLQG(K, P, c), D))
    assert lqr > 2.5 * max(pid, lqg)


def test_flexible_mode_alone_destabilizes_rigid_design():
    """LQR designed on the rigid model is unstable with a 150 Hz structural mode (known finding)."""
    r = simulate_realistic(P, single_layer("L5 Flexibility"), DiscreteLQR(K), D)
    assert r.diverged


def test_noise_is_reproducible_with_seed():
    c = level(2)
    a = simulate_realistic(P, c, DiscreteLQR(K), D, seed=7, t_end=1.0)
    b = simulate_realistic(P, c, DiscreteLQR(K), D, seed=7, t_end=1.0)
    assert np.array_equal(a.los_deg, b.los_deg)


def test_wide_notch_stabilizes_flexible_mode():
    from loslab.realistic import NotchFiltered
    c = single_layer("L5 Flexibility")
    r = simulate_realistic(P, c, NotchFiltered(DiscreteLQR(K), 150.0, zeta_p=1.5), D)
    assert not r.diverged


def test_wide_notch_costs_little_on_rigid_model():
    from loslab.realistic import NotchFiltered
    base = rms_after(simulate_realistic(P, level(0), DiscreteLQR(K), D))
    notch = rms_after(simulate_realistic(P, level(0),
                                         NotchFiltered(DiscreteLQR(K), 150.0, zeta_p=1.5), D))
    assert notch < base * 1.02


def test_ulog_reader_on_px4_log():
    from pathlib import Path
    from loslab.ulog import airborne_window, body_rates
    logs = sorted((Path(__file__).resolve().parents[1] / "data" / "px4").glob("*.ulg"))
    if not logs:
        pytest.skip("no .ulg file (not included in the repo)")
    for log in logs:                      # every log, not just whichever the OS lists first
        t, w, topic = body_rates(log)
        a, b = airborne_window(log)
        assert topic == "sensor_combined" and w.shape[1] == 3
        assert np.all(np.diff(t) > 0)
        fs = 1 / np.median(np.diff(t))
        assert 150 < fs < 300, f"{log.name}: {fs:.0f} Hz"   # flight A ~200 Hz, flight B ~222 Hz
        assert 0 < a < b <= t[-1]
