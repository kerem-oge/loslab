"""Virtual camera tests."""
import numpy as np

from loslab.camera import CameraSpec, make_scene, render


def test_shift_matches_ifov():
    spec = CameraSpec(noise_sigma=0.0, exposure_samples=1)
    scene = make_scene(spec)
    rng = np.random.default_rng(0)
    a = render(scene, spec, [0.0], rng)
    b = render(scene, spec, [10 * spec.ifov_deg], rng)     # 10 piksel
    assert np.allclose(a[10:], b[:-10], atol=1e-9)


def test_motion_blur_reduces_sharpness():
    spec = CameraSpec(noise_sigma=0.0)
    scene = make_scene(spec)
    rng = np.random.default_rng(0)
    still = render(scene, spec, [0.0] * 5, rng)
    moving = render(scene, spec, np.linspace(0, 20 * spec.ifov_deg, 5), rng)
    assert np.abs(np.diff(moving, axis=0)).mean() < np.abs(np.diff(still, axis=0)).mean()
