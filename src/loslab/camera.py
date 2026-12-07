"""Virtual IR camera.

A simple pinhole camera model with no extra dependencies:
- Synthetic thermal scene (white-hot): cold sky, terrain texture, road, building, vehicle.
- The line-of-sight (LOS) error becomes a vertical pixel shift (single axis = pitch).
- Motion during the exposure creates motion blur, by averaging sub-samples.
- Detector noise (NETD-like) is added to every frame.

The scene is fully synthetic; no real sensor or target data is used.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class CameraSpec:
    width: int = 640
    height: int = 512
    hfov_deg: float = 1.5          # narrow field of view, long-range observation
    exposure_s: float = 8e-3       # integration time
    exposure_samples: int = 5
    noise_sigma: float = 0.012     # detector noise in normalized intensity

    @property
    def ifov_deg(self) -> float:
        """Angle per pixel (instantaneous FOV) [°/pixel]."""
        return self.hfov_deg / self.width


def make_scene(spec: CameraSpec, margin: int = 260, seed: int = 1,
               margin_x: int = 0) -> np.ndarray:
    """Synthetic thermal scene (0–1), large enough for the camera to shift over.

    margin: vertical margin; margin_x: horizontal margin (for 3-axis rendering).
    """
    rng = np.random.default_rng(seed)
    H, W = spec.height + 2 * margin, spec.width + 2 * margin_x
    yy, xx = np.mgrid[0:H, 0:W].astype(float)

    # terrain: multi-scale smoothed noise
    terrain = sum(ndimage.gaussian_filter(rng.normal(size=(H, W)), s) * w
                  for s, w in [(40, 6.0), (12, 2.0), (3, 0.6)])
    terrain = 0.30 + 0.06 * terrain / np.abs(terrain).max()

    # horizon: cold sky on top
    horizon = margin + 0.30 * spec.height
    sky = 1 / (1 + np.exp((yy - horizon) / 6.0))
    img = sky * (0.08 + 0.04 * yy / horizon) + (1 - sky) * terrain

    # road: slightly warm band in perspective
    cy = margin + spec.height * 0.5
    road_center = W * 0.5 + (yy - horizon) * 0.55
    road_half = 6 + (yy - horizon).clip(0) * 0.12
    road = (np.abs(xx - road_center) < road_half) & (yy > horizon)
    img[road] = 0.40 + 0.02 * rng.normal(size=road.sum())

    def rect(x0, y0, w, h, val):
        img[int(y0):int(y0 + h), int(x0):int(x0 + w)] = val

    # building and warm windows
    bx, by = W * 0.18, horizon - 55
    rect(bx, by, 120, 90, 0.42)
    for i in range(4):
        for j in range(3):
            rect(bx + 12 + i * 27, by + 12 + j * 26, 14, 14, 0.72)

    # vehicle: at the image center, hot engine area
    vx, vy = W * 0.5 - 30, cy - 14
    rect(vx, vy, 60, 26, 0.55)
    rect(vx + 4, vy + 4, 16, 18, 0.95)
    rect(vx + 46, vy + 20, 12, 6, 0.85)       # exhaust
    for wx in (vx + 8, vx + 44):               # wheels
        rect(wx, vy + 24, 10, 6, 0.70)

    # hot spots: rocks / heat sources
    for _ in range(25):
        x0, y0 = rng.uniform(0, W), rng.uniform(horizon + 20, H)
        r = rng.uniform(1.5, 4)
        img += 0.25 * np.exp(-((xx - x0) ** 2 + (yy - y0) ** 2) / (2 * r**2))

    return ndimage.gaussian_filter(img, 0.8).clip(0, 1)


def render(scene: np.ndarray, spec: CameraSpec, los_deg_samples: np.ndarray,
           rng: np.random.Generator, margin: int = 260) -> np.ndarray:
    """One frame: average of the LOS samples over the exposure + noise."""
    acc = np.zeros((spec.height, spec.width))
    for los in los_deg_samples:
        dy = los / spec.ifov_deg                       # looking up -> scene shifts down
        y0 = margin + dy
        iy = int(np.floor(y0))
        frac = y0 - iy
        a = scene[iy:iy + spec.height]
        b = scene[iy + 1:iy + 1 + spec.height]
        if a.shape[0] < spec.height or b.shape[0] < spec.height:
            continue                                   # outside the scene
        acc += (1 - frac) * a + frac * b
    frame = acc / len(los_deg_samples)
    frame += rng.normal(0, spec.noise_sigma, frame.shape)
    return frame.clip(0, 1)


def render2d(scene: np.ndarray, spec: CameraSpec, angle_samples_deg: np.ndarray,
             rng: np.random.Generator, margin: int = 260, margin_x: int = 260) -> np.ndarray:
    """3-axis frame: yaw -> horizontal shift, pitch -> vertical shift, roll -> image rotation.

    angle_samples_deg: (n, 3) array [roll, pitch, yaw], sub-samples within the exposure.
    """
    H, W = spec.height, spec.width
    cy, cx = (H - 1) / 2, (W - 1) / 2
    acc = np.zeros((H, W))
    for roll, pitch, yaw in angle_samples_deg:
        a = np.radians(roll)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        center_in = np.array([margin + cy + pitch / spec.ifov_deg,
                              margin_x + cx + yaw / spec.ifov_deg])
        offset = center_in - R @ np.array([cy, cx])
        acc += ndimage.affine_transform(scene, R, offset=offset, output_shape=(H, W),
                                        order=1, mode="nearest")
    frame = acc / len(angle_samples_deg)
    frame += rng.normal(0, spec.noise_sigma, frame.shape)
    return frame.clip(0, 1)
