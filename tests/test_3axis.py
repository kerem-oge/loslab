"""Tests for the 3-axis model."""
from dataclasses import replace

import numpy as np
import pytest

from loslab import AxisParams, LQRController, sine
from loslab.camera import CameraSpec, make_scene, render2d
from loslab.gimbal3d import (Gimbal3Params, StateFeedback3, lqr_decentralized, lqr_mimo,
                             simulate3)
from loslab.realism import level
from loslab.realistic import DiscreteLQR, rms_after, simulate_realistic


def test_reduces_to_single_axis_when_uncoupled():
    """Diagonal inertia + pitch-only disturbance -> same result as the single-axis model."""
    p3 = Gimbal3Params(J=np.diag([0.02, 0.02, 0.02]))
    r3 = simulate3(p3, level(0), StateFeedback3(lqr_decentralized(p3), "dec"),
                   lambda t: np.array([0.0, 0.02 * np.sin(2 * np.pi * 2 * t), 0.0]), t_end=3.0)
    p1 = AxisParams(J=0.02)
    r1 = simulate_realistic(p1, level(0), DiscreteLQR(LQRController.design(p1).K),
                            sine(0.02, 2.0), t_end=3.0)
    i = r3.t >= 1.0
    assert np.sqrt(np.mean(r3.angles_deg[i, 1] ** 2)) == pytest.approx(rms_after(r1), rel=1e-3)


def test_mimo_angle_gains_equal_sqrt_q_over_r():
    """With these weights the MIMO LQR angle gains do not depend on inertia: √(Q/R)·I."""
    K = lqr_mimo(Gimbal3Params())
    assert np.allclose(K[:, :3], np.sqrt(100 / 0.1) * np.eye(3), atol=1e-3)


def test_render2d_zero_angles_is_center_crop():
    spec = CameraSpec(noise_sigma=0.0, exposure_samples=1)
    scene = make_scene(spec, margin_x=260)
    img = render2d(scene, spec, np.zeros((1, 3)), np.random.default_rng(0), margin_x=260)
    crop = scene[260:260 + spec.height, 260:260 + spec.width]
    assert np.allclose(img, crop, atol=1e-9)
