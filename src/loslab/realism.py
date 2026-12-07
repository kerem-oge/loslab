"""Realism layers L0–L5.

Each level adds one imperfection on top of the previous one (cumulative ladder).
For ablation, each layer can also be added to L0 on its own.

IMPORTANT: values come from datasheets and assumptions and were not calibrated
against measurements. The source is noted next to each field.
"""
from __future__ import annotations

from dataclasses import dataclass, replace


@dataclass(frozen=True)
class Realism:
    # --- Control loop ---
    Ts: float = 1e-3                 # controller sample period [s] (L0: 1 kHz)
    delay_steps: int = 0             # computation/communication delay [samples]

    # --- L1: actuator ---
    u_max: float | None = None       # torque saturation [N*m]
    slew: float | None = None        # torque slew-rate limit [N*m/s]

    # --- L2: sensor (MPU6050-like) ---
    gyro_noise_density: float = 0.0  # [°/s/√Hz]
    gyro_bias: float = 0.0           # residual constant bias after calibration [°/s]
    gyro_lsb: float = 0.0            # quantization step [°/s]
    angle_noise: float = 0.0         # angle estimate noise, RMS [°]

    # --- L4: friction and cable ---
    coulomb: float = 0.0             # Coulomb friction [N*m]
    cable_k: float = 0.0             # cable spring constant [N*m/rad]
    base_rate_amp: float = 0.0       # UAV body angular-rate amplitude [°/s]

    # --- L5: structural flexibility ---
    flex_freq: float | None = None   # resonance frequency [Hz]
    flex_zeta: float = 0.02          # modal damping ratio
    payload_frac: float = 0.7        # fraction of total inertia on the camera (payload) side


# Layer definitions: each changes only its own fields.
LAYERS: dict[str, dict] = {
    "L1 Actuator limits": dict(
        u_max=0.025,                 # assumption: 1.25× the disturbance amplitude
        slew=5.0,                    # assumption
    ),
    "L2 IMU errors": dict(
        gyro_noise_density=0.005,    # MPU6050 datasheet, typical value
        gyro_bias=0.5,               # assumption: residual after calibration
        gyro_lsb=1 / 131,            # MPU6050, 131 LSB/(°/s) in the ±250 °/s range
        angle_noise=0.01,            # assumption: fused angle estimate
    ),
    "L3 500 Hz + delay": dict(
        Ts=2e-3,                     # 500 Hz
        delay_steps=1,               # 1 sample (2 ms)
    ),
    "L4 Friction + cable": dict(
        coulomb=0.003,               # assumption, order of magnitude for small gimbals in the literature
        cable_k=0.05,                # assumption
        base_rate_amp=10.0,          # assumption: body oscillation at the disturbance frequency
    ),
    "L5 Flexibility": dict(
        flex_freq=150.0,             # assumption: typical order for small gimbals; to be refined with FEA
        flex_zeta=0.02,
        payload_frac=0.7,
    ),
}

LEVEL_NAMES = ["L0 Ideal"] + list(LAYERS)


def level(n: int) -> Realism:
    """Cumulative level: L0 + the first n layers."""
    cfg = Realism()
    for name in list(LAYERS)[:n]:
        cfg = replace(cfg, **LAYERS[name])
    return cfg


def single_layer(name: str) -> Realism:
    """Ablation: L0 + a single layer only."""
    return replace(Realism(), **LAYERS[name])
