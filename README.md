# LOSLab — From ideal LQR to a realistic gimbal

[![tests](https://github.com/kerem-oge/loslab/actions/workflows/ci.yml/badge.svg)](https://github.com/kerem-oge/loslab/actions/workflows/ci.yml)
**[▶ Live simulator](https://kerem-oge.github.io/loslab/)**

![E5 virtual IR camera](results/videos/e5_camera.gif)

**Live simulator:** [kerem-oge.github.io/loslab](https://kerem-oge.github.io/loslab/), or open `docs/index.html` locally (English by default, Turkish available).
Pick a controller, switch imperfections on one by one, and watch the virtual IR camera and the
body motion in real time. The model is the same as in this package (ported to JavaScript; an automated
test checks it matches the Python version to ~1e-7), with 60 s of data from each of two PX4 flights embedded.

A line-of-sight (LOS) stabilization simulator for UAV imaging gimbals.
The main question: **how much does the textbook ideal LQR degrade as real-world imperfections
(noise, delay, saturation, friction, structural vibration) are added one at a time?**

> Status: v0.9 — E1 (MATLAB validation), E2 (realism ladder + ablation), E3 (flexibility +
> notch filter), E4 (Monte Carlo with PX4 flight data), E5 (virtual IR camera), E6 (3 axes),
> E7 (fair comparison with every controller tuned separately + stability margins).
> What was checked, how, and the known limits: **[VERIFICATION.md](VERIFICATION.md)**.

## Key results

Numbers are single-axis and from simulation; details are in the sections below.

1. **The most harmful single imperfection is gyro bias.** A residual bias of 0.5 °/s multiplies
   the error of a controller without integral action (LQR) by ~3.5 (E2). Tuning does not fix it:
   even the best-tuned LQR is 4.6× worse than LQG in calm flight (E7). The fix is structural:
   integral action (PID, LQI) or a Kalman filter that estimates the bias (LQG).
2. **After fair tuning, the best controller is the margin-constrained LQG.** With every controller
   tuned over its own parameters under a gain/phase margin constraint and tested on 260 unseen
   systems, LQG cut the median error by 39% vs. PID in calm flight and by 31% under a sine
   disturbance (E7). The earlier E4 result "PID leads on real flight data" came from leaving the
   Kalman filter untuned; it has been retracted.
3. **Tuning for performance alone erodes robustness.** The unconstrained tuned LQG ends up with
   a 23° phase margin at 500 Hz; one extra sample of delay leaves it at 5° (GM 1.1 dB). The
   PM ≥ 35°, GM ≥ 6 dB constraint costs little median performance and halves its sine-test tail
   (95th percentile 0.018° → 0.009°) (E7). *Corrected in v0.9: the much larger 0.14° tail
   reported in v0.8 came mostly from the LQG being fed the wrong torque (see below).*
4. **A controller designed on a rigid model is not robust to structural flexibility.** A mode
   between 60 and 300 Hz destabilizes it; a wide notch filter rescues it even when the mode
   frequency is off by 40% (E3).
5. **In aggressive flight the limit is the motor, not the controller.** On a quadrotor rotating at
   36 °/s RMS, 25 mN·m of torque is not enough: all four controllers lose the target in ~19% of the
   runs; with 4× the torque most of those losses go away (E4, E7).
6. **In 3 axes, MIMO LQR is no better than per-axis LQR** (coupling ratio up to 0.80; E6).

## What changed in v0.9

After an external review of v0.8, three issues in the model were confirmed and fixed. The tables and
figures below are re-run with the fixes; old values are kept in git history.

- **LQG torque feedback:** with `feed_applied=True`, the LQG was given the delayed and clipped
  command, ignoring the actuator slew limit, so it could believe a torque the motor never delivered.
  It now gets the mean torque the actuator actually delivered over the last control interval.
  This mainly helped the unconstrained LQG: its sine-test tail fell from 0.14° to 0.018°, so the
  v0.8 conclusion about margins (key result 3) was overstated and has been rewritten.
- **Kalman process noise:** `Qd ≈ G·Qc·Gᵀ·Ts` dropped the angle terms the rate noise builds up
  within one step; it is now discretized exactly (Van Loan). The covariance update uses the Joseph
  form, which keeps it symmetric and positive semi-definite. Both are in the Python and JS cores.
- **Browser ↔ Python check is now a test:** `tests/test_web_parity.py` runs the simulator's
  JavaScript core with Node.js on 30 noise-free cases; it agrees with Python to ~1e-7.

Only the LQG numbers changed (PID, LQR and LQI do not use this feedback and came out identical).

## E2 — Realism ladder (single axis, 2 Hz disturbance, 5 seeds)

| Finding | Number |
| --- | --- |
| RMS LOS error with all imperfections on (L5) | LQG 0.0219° · PID 0.0269° · LQR 0.0563° |
| Most harmful single imperfection: gyro bias (0.5 °/s) | LQR error ×3.49; PID ×1.01 (integral), LQG ×1.01 (bias estimation) |
| Friction + body motion + cable | ×1.19 for every controller; torque saturated 22–28% of the time in the full stack |
| 150 Hz structural mode, alone on the ideal model | All three controllers unstable (5/5 seeds) |

- **On a single axis, LQR = PD.** In the 2-state model, LQR state feedback is a PD controller;
  the PID here adds an integral to the same P and D gains. The MIMO design did not help in 3 axes
  either (see E6); the difference is on the estimation (Kalman) side.
- **Read the flexibility result carefully.** In the full stack (L5) the system stays stable, but
  that comes from other nonlinear effects (actuator slew limit, friction), not from the design;
  which one keeps it stable has not been isolated yet. The controller designed on the rigid model
  is not robust to this mode; the fix is in E3.

![E2 ladder](results/figures/e2_ladder.png)
![E2 ablation](results/figures/e2_ablation.png)

## E3 — Flexibility: from unstable to stable

The LQR designed on the rigid model is unstable with a structural mode anywhere between 60 and
300 Hz (at 1 kHz sampling the first stable point is 400 Hz). A notch filter tuned to 150 Hz was
added to the measurements, and the case where the actual mode frequency differs from the design
value was swept.

![E3 stability map](results/figures/e3_stability_map.png)

- **Narrow notch (ζp = 0.3)** only works at exactly 150 Hz; if the FEA estimate is off by 10%, the
  system is unstable.
- **Wide notch (ζp = 1.5)** is stable over 90–225 Hz (0.6–1.5× the design frequency); it is
  unstable at 300 Hz, and this limit is left open here.
- **Lowering the bandwidth (R = 1)** works above 180 Hz but roughly triples the error.

| Controller | Rigid (L0) | L0 + 150 Hz mode | All imperfections (L5) |
| --- | --- | --- | --- |
| PID | 0.0181° | unstable | 0.0269° |
| PID + wide notch | 0.0181° | 0.0181° | 0.0246° |
| LQR | 0.0159° | unstable | 0.0563° |
| LQR + wide notch | 0.0160° | 0.0160° | 0.0558° |
| LQG | 0.0159° | unstable | 0.0219° |
| **LQG + wide notch** | **0.0160°** | **0.0160°** | **0.0208°** |

The cost of the wide notch on the rigid model is below 1%. The best result is LQG + wide notch.

## E4 — Monte Carlo with real flight data

The disturbance comes from two public PX4 flight logs ([source and license](data/px4/README.md)):
**Flight A** is calm (PX4_FMU_V4, Loiter/Offboard, 11.1 min airborne, body rate 5.4 °/s RMS) and
**Flight B** is aggressive (MICOAIR_H743_V2, Position/Follow Target, 2.1 min airborne, 36.5 °/s RMS).
Body motion reaches the gimbal through friction and the cable; all imperfections are on. In each
run the "true" system was randomly perturbed (inertia ±20%, friction and cable ±50%, gyro bias
0–1 °/s, structural mode 112–188 Hz, delay 0–2 samples, a random 10 s of the flight, a random
axis), and the same system was applied to all four controllers. 150 runs per flight.

![PX4 spectrum](results/figures/e4_px4_psd.png)
![E4 Monte Carlo](results/figures/e4_montecarlo.png)

| Controller | A: median | A: worst | B: median | B: target lost (>30°) |
| --- | --- | --- | --- | --- |
| **PID + notch** | **0.0038°** | **0.0069°** | **0.0119°** | 32/150 |
| LQR + notch | 0.0555° | 0.1054° | 0.0996° | 32/150 |
| LQG + notch | 0.0039° | 0.0109° | 0.0250° | 32/150 |
| LQG (no notch) | 0.0039° | 0.0110° | 0.0259° | 32/150 |

- ~~PID + notch was the best option on real flight vibration.~~ **Corrected by E7:** this ranking
  came from tuning the Kalman filter once for the sine disturbance and leaving it there, and from
  the LQG not knowing its own delay. With every controller tuned separately, LQG takes the lead in
  calm flight. The table stays as a record of the first comparison.
- **In aggressive flight the problem is the motor, not the controller.** In ~21% of the runs on B,
  all four controllers lost the target; the losses cluster in the most active first 40 seconds of
  the flight. The 25 mN·m torque limit saturates continuously. When the 6 lost runs were repeated
  with 4× the torque (100 mN·m), 5 of them came back to 0.013–0.037° error (one stayed at 1.07°).
  The result is a design requirement: this gimbal needs a stronger motor for aggressive flight.
- **The LQG without a notch did not go linearly unstable in any of the 300 runs**; in the full
  imperfection stack the flexibility stays bounded thanks to the actuator slew limit and friction
  (E2). The design itself is still not robust to this mode (E3).

## E5 — Virtual IR camera

With all imperfections on (L5), the LOS error was fed into a virtual narrow-FOV IR camera
(1.5° horizontal FOV, 640×512). Motion blur during the exposure (8 ms) and detector noise are
modeled. The scene is fully synthetic.

| Controller | RMS LOS error | RMS image shift | Peak shift |
| --- | --- | --- | --- |
| LQR — rigid design | 0.0555° | 23.7 px | 37.1 px |
| LQG + wide notch | 0.0207° | 8.8 px | 15.4 px |

Video: `results/videos/e5_camera.mp4` · Overlay: `results/figures/e5_jitter_overlay.png`

Note: the camera model is written in numpy with no extra dependencies (instead of PyVista); since
it is single-axis, the shift is vertical only.

## E6 — 3 axes

The camera is modeled as a rigid body: Euler equations, the gyroscopic term, and attitude as a
quaternion. Cross-axis coupling comes from the off-diagonal inertia terms (an assumption).
Disturbance: roll 3 Hz, pitch 2 Hz, yaw 1 Hz, 0.02 N·m on each axis. L4 and L5 are not in the
3-axis model yet.

![E6 3 axes](results/figures/e6_3axis_ladder.png)

| Controller | L0 Ideal | L3 (IMU + 500 Hz + delay) | L3 roll |
| --- | --- | --- | --- |
| PID (per axis) | 0.0314° | 0.0347° | 0.0146° |
| LQR (decentralized) | 0.0269° | 0.0801° | 0.0542° |
| LQR (MIMO) | 0.0269° | 0.0807° | 0.0540° |
| **LQG (MIMO)** | **0.0269°** | **0.0289°** | **0.0131°** |

- **MIMO LQR is no better than LQR designed per axis.** Even with the off-diagonal inertia scaled
  up 3.8× (cross-axis coupling ratio 0.80), both designs have the same error: 0.0269°. Reason:
  with these weights the angle gains do not depend on inertia (K_θ = √(Q/R)·I); high-gain feedback
  suppresses the coupling. `results/tables/e6_coupling.csv`
- **The single-axis finding holds in 3 axes too:** gyro bias roughly triples the LQR error; LQG
  prevents this by estimating the bias. On the virtual camera (L3): LQR 34.6 px, LQG 12.2 px RMS.

![E6 virtual camera](results/videos/e6_camera_3axis.gif)

### Realism levels

Source: `src/loslab/realism.py`. Values are not calibrated against measurements.

| Level | Added imperfection | Value | Source |
| --- | --- | --- | --- |
| L1 | Torque saturation, slew | 0.025 N·m, 5 N·m/s | Assumption |
| L2 | Gyro noise, bias, quantization; angle noise | 0.005 °/s/√Hz, 0.5 °/s, 1/131 °/s; 0.01° | MPU6050 datasheet + assumption |
| L3 | Sampling + delay | 500 Hz, 1 sample | Assumption |
| L4 | Coulomb friction, cable spring, body oscillation | 0.003 N·m, 0.05 N·m/rad, 10 °/s | Assumption |
| L5 | Structural mode | 150 Hz, ζ = 0.02, 70% of the mass on the camera | Assumption (to be refined with FEA) |

## E7 — Fair comparison: every controller tuned separately

The earlier experiments had two weaknesses: the PID took its P and D gains from the LQR, and the
LQG Kalman filter was tuned once for the sine disturbance and left there. E7 closes both.

**Method** (`experiments/e7_fair_tuning.py`):

- **Tuned parameters:** PID (kp, ki, kd); LQR (Q = diag(q_θ, q_ω)); LQI, i.e. LQR with integral
  action (q_∫, q_θ, q_ω); LQG (q_θ, q_ω, and the Kalman disturbance and bias random-walk noise).
  All use the same wide notch filter.
- **Train / test split:** tuning used 18 training scenarios (6 calm flight, 6 aggressive flight,
  6 sine; the system randomly perturbed in each). Results were measured on 260 test scenarios
  never used in training: the random systems of E4 (100 per flight) and 60 new sine scenarios.
- **Objective and method:** geometric mean of the RMS LOS error, with loss of control counted as
  2°. Nelder–Mead in log-parameter space. Every controller got the same budget: 61 evaluations,
  including one restart. The restart improved PID, LQR and LQI by at most 1.2% and LQG by up to
  4.5%, so the LQG tuning is the least converged (if anything, this works against LQG).
- **Two tunings:** unconstrained, and constrained on stability margins. The constraint is phase
  margin ≥ 35° and gain margin ≥ 6 dB at 500 Hz sampling with 1 sample of delay; a violation
  penalizes the objective.
- **Common settings:** the LQG is told the torque the actuator actually delivered (after delay,
  slew and saturation; v0.9). PID and LQI use conditional integration
  (anti-windup). These settings are applied identically to all controllers.

![E7 fair comparison](results/figures/e7_fair_comparison.png)

Main table, test results of the margin-constrained tuning (median RMS LOS error; 95th percentile
in parentheses):

| Controller | Calm flight (100) | Aggressive flight (100): median · lost | Sine (60) | PM / GM @ 500 Hz, 1 delay |
| --- | --- | --- | --- | --- |
| PID | 0.0041° (0.0069°) | 0.0071° · 19 | 0.0095° (0.0268°) | 38.3° / 7.2 dB |
| LQR | 0.0116° (0.0206°) | 0.0253° · 19 | 0.0162° (0.1383°) | 35.0° / 10.5 dB |
| LQI | 0.0038° (0.0067°) | 0.0071° · 19 | 0.0102° (0.0208°) | 38.1° / 7.5 dB |
| **LQG** | **0.0025° (0.0033°)** | 0.0082° · 19 | **0.0066° (0.0093°)** | 35.0° / 7.6 dB |

For comparison, the initial settings (the E4 values): PID 0.0039°, LQR 0.0516°, LQG 0.0039°
(calm-flight median). All numbers: `results/tables/e7_summary.csv`,
`e7_summary_constrained.csv` (margin-constrained), `e7_margins.csv`, `e7_tuned_params*.json`.

- **LQG is best in calm flight and under the sine disturbance:** its median error is 39% lower
  than PID in calm flight and 31% lower under the sine. Its tails are also the narrowest: 0.0033°
  at the 95th percentile in calm flight.
- **In aggressive flight PID and LQI are slightly ahead on the median:** both 0.0071°, LQG 0.0082°.
  (Without the margin constraint LQG reaches 0.0059°, but with the thin margins described below.)
  The number of losses is the same for all four controllers (19/100): the limit is motor torque,
  not the controller.
- **PID and LQI are practically identical.** On a single axis the LQI structure is a PID; tuned for
  the same objective, they end up in the same place. This is also a sign that the tuning behaves
  consistently.
- **The price of margins:** the unconstrained tuned LQG has PM 23° / GM 5.7 dB at 500 Hz with one
  sample of delay, and PM 5° / GM 1.1 dB with two. Its sine-test tail is 0.018° (95th percentile);
  the constraint brings it to 0.009°, while the calm-flight median moves from 0.0023° to 0.0025°.
- **First-round record:** the first round of tuning was done without anti-windup. The tuned PID
  showed errors up to 3° in 8/60 sine test scenarios because of integrator windup under
  saturation. Those results are kept in `results/tables/e7_round1_*`.

![E7 convergence](results/figures/e7_tuning_convergence.png)

### The linear analysis agrees with the simulation

`src/loslab/analysis.py` computes each controller's open-loop gain in discrete time, including
ZOH, sampling, delay, the notch filter and, for LQG, the steady-state Kalman gain.

- **The known LQR guarantee holds:** in the near-continuous case (0.1 ms, no delay) the phase
  margin is 86.5° and the gain margin infinite; theory says ≥ 60° and infinite.
- **Analysis and simulation give the same limit:** at 500 Hz, the analysis gives a phase margin
  of 0.2° at 4 samples of delay and −19° at 5. The simulation stays stable at 4 samples and
  diverges at 5 (`tests/test_analysis.py`).

## E1 — Validation against MATLAB/Simulink

The Python simulator was compared with the earlier MATLAB/Simulink study (`matlab_ref/`) under
the same parameters and disturbance. The LQR gain is identical: K = [31.6228, 3.3463].

| Disturbance | RMS LOS error — MATLAB | Python | Difference |
| --- | --- | --- | --- |
| 1 Hz | 0.021679° | 0.021691° | +0.06 % |
| 2 Hz | 0.016277° | 0.015924° | −2.17 % |
| 5 Hz | 0.007720° | 0.007636° | −1.08 % |

The difference in peak LOS error is below 0.15%. The RMS difference comes from Simulink's
variable-step solver logging the output at non-uniform time points.
Details: `results/tables/e1_validation.csv`.

![E1](results/figures/e1_validation.png)

## Model

Single axis: `J·θ̈ + b·θ̇ = u + d`, state `x = [θ, ω]`.
The parameters (J = 0.02 kg·m², b = 0.01 N·m·s/rad, Q = diag(100, 1), R = 0.1) are
illustrative; they were not measured on a real gimbal.

## Running

```bash
pip install -e ".[dev]"
pytest -q                                  # validation tests
python experiments/e1_validate_matlab.py   # E1 table and figure
python experiments/e2_ladder.py            # E2 ladder + ablation (~40 s)
python experiments/e3_flex.py              # E3 stability map + summary (~30 s)
python experiments/e4_px4_montecarlo.py    # E4: 2 flights × 150 runs (~25 min, 2 cores)
                                           #     --plot-only redraws from the saved CSV
python experiments/e5_camera.py            # E5 video (MP4 needs ffmpeg) + GIF (~20 s)
python experiments/e6_3axis.py             # E6 3 axes: ladder, coupling, video (~3–4 min)
python experiments/e7_fair_tuning.py tune  # E7 tuning (~10 min); then tune-constrained,
                                           # test, test-constrained, margins, plot (~45 min total)
```

## Repository layout

```
src/loslab/       params, plant, controllers, sim (E1, continuous)
                  analysis (discrete-time gain/phase margins), ulog (dependency-free PX4 ULog reader),
                  gimbal3d (3 axes, quaternion, MIMO LQR/LQG), camera (virtual IR camera),
                  realism (L0–L5), realistic (sensor, discrete PID/LQR/LQG, notch filter, actuator, flexible plant)
experiments/      e1_validate_matlab.py, e2_ladder.py, e3_flex.py, e4_px4_montecarlo.py,
                  e5_camera.py, e6_3axis.py, e7_fair_tuning.py
docs/             live browser simulator (single file, EN/TR; served by GitHub Pages)
data/px4/         gyro data extracted from PX4 flight logs (.npz) and source information
tests/            LQR gain, RK4 accuracy, E1 tolerance, bias estimation, Kalman covariance,
                  flexibility and notch, stability margins, browser ↔ Python parity
matlab_ref/       earlier MATLAB script and results table
results/          generated tables, figures and videos
```

## Limitations

- Simulation only; not validated on hardware.
- The E3 stability map uses a single seed under a sine disturbance. The linear analysis (E7) is
  for the rigid model; margins with the flexible mode have not been computed analytically yet.
- The angle measurement is assumed drift-free. In reality the inertial angle comes from integrating
  the gyro, so gyro bias also leaks into the angle; this assumption may favor controllers with
  integral action.
- The LQG in E2–E6 is the simple version that is fed its own last command. E7 feeds it the torque
  the actuator actually delivered (after delay, slew and saturation).
- E4 uses two flight logs and a single axis; body motion reaches the gimbal only through friction
  and the cable (no extra external torque).
- The 3-axis model neglects gimbal frame kinematics; torque acts directly about the camera axes.
- Realism parameters come from datasheets and assumptions; they were not calibrated against
  measurements.
- Body motion and the disturbance torque are defined independently at the same frequency (they
  are not physically linked).

License: MIT
