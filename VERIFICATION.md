# Verification log

This file collects in one place why the results can be trusted and where they cannot. Every
item links to a test, script or table, and all of them can be re-run.

## 1. Model and solver accuracy

| Check | How | Result | Evidence |
| --- | --- | --- | --- |
| Agreement with the earlier MATLAB/Simulink model | RMS/peak error under the same parameters and disturbance | Identical LQR gain (K = [31.6228, 3.3463]); RMS difference 0.06–2.2%, peak difference < 0.15% | `tests/test_core.py::test_e1_within_tolerance`, `results/tables/e1_validation.csv` |
| RK4 integration | Compared with the exact solution of the linear closed loop (`scipy.signal.lsim`) | Largest difference < 1e-6 rad | `test_rk4_matches_exact_linear_solution` |
| Step-size convergence | Result when dt is halved | Difference < 1e-8 | `test_step_size_convergence` |
| Energy conservation | Angular rate without damping or input | Stays constant | `test_energy_without_damping_or_input` |
| 3-axis model | Same as single axis when uncoupled? | Relative difference < 1e-3 | `test_reduces_to_single_axis_when_uncoupled` |
| E7 tuning step (0.5 ms) | Same scenarios at 0.2 ms | RMS values agree to 3 digits | E7 script, `DT_TUNE` comment |
| Browser simulator (JavaScript) | Same scenarios as Python (JS single seed / Python mean of 5 seeds) | Ideal LQR 0.0159° / 0.0159°; with all imperfections PID 0.0265° / 0.0269°, LQR 0.0555° / 0.0563°, LQG 0.0233° / 0.0232° | `docs/index.html`, README |

## 2. Consistency with control theory (independent of the simulation)

| Check | Expected | Result | Evidence |
| --- | --- | --- | --- |
| Classical LQR margin guarantee | Phase margin ≥ 60°, infinite gain margin in continuous time | At 0.1 ms sampling PM = 86.5°, GM = ∞ | `tests/test_analysis.py::test_lqr_classical_margin_guarantee` |
| Delay shrinks the margins | PM should fall as delay grows | 1 kHz/0: 58.5° → 500 Hz/1: 40.7° → 500 Hz/2: 22.5° | `test_margins_shrink_with_delay`, `results/tables/e7_margins.csv` |
| Linear analysis = simulation | The stability limit predicted by the analysis should also appear in simulation | At 500 Hz the analysis gives PM = 0.2° at 4 samples of delay (marginal) and −19° at 5. Simulation: stable at 4, diverges at 5 | `test_loop_gain_matches_simulation_crossover`, README |
| Gyro bias and integral action | Integral action should remove the constant offset caused by bias | LQI error below half of LQR's | `test_lqi_removes_gyro_bias_offset` |
| LQG bias estimation | The Kalman filter should find the bias | Estimate within ±20% of the true value | `test_lqg_estimates_gyro_bias` |

## 3. Experiment design

- **Controlled randomness:** every scenario has a fixed seed; the same seed gives the same result
  (`test_noise_is_reproducible_with_seed`). In the Monte Carlo the same random system is applied
  to all controllers (paired comparison).
- **Separate tuning and testing (E7):** controllers were tuned on 18 training scenarios, and
  results were measured on 260 unseen test scenarios (the random systems of E4 + 60 new sine
  scenarios).
- **Equal tuning budget:** 61 objective evaluations per controller; the restart improved the
  objective by at most 1.8%, so the tuning had practically converged.
- **Stability margin constraint:** tuning for performance alone lowered the margins (LQG: PM 25° at
  500 Hz with 1 sample of delay). A second tuning was therefore run with PM ≥ 35°, GM ≥ 6 dB;
  the main results are reported with this constrained version.

## 4. Errors found and fixed along the way

The best evidence that something was "checked" is that the check caught something.

| What | How it was noticed | Fix |
| --- | --- | --- |
| The assumption "LQR will show its advantage in 3 axes" | E6: MIMO LQR came out identical to per-axis LQR (coupling ratio up to 0.80) | Claim retracted in the README; explanation added (K_θ = √(Q/R)·I) |
| The PID in E2–E4 was really LQR + integral | Code review | In E7 the PID is tuned independently over its three gains |
| The LQG prediction step did not know its own delay | Code review | E7 uses `feed_applied=True`: the command actually applied is fed to the filter |
| Integrator windup | E7 first round: tuned PID showed errors up to 3° in 8/60 sine test scenarios | Conditional integration (clamping anti-windup). First-round results were not deleted: `results/tables/e7_round1_*` |
| Instability count mislabeled | E4: runs counted as "unstable" in aggressive flight were really target losses from torque saturation | Relabeled "target lost"; shown that 5 of 6 losses recover with 4× the torque |
| The ULog test assumed 200 Hz for every log | Failed on Windows, where the files are listed in a different order and flight B came first: its gyro is logged at ~222 Hz with gaps | The test now checks every log against a plausible range (150–300 Hz); the rates are documented in `data/px4/README.md` |
| ULog reader returned zero records | Empty array on the first read | Records written without trailing padding bytes are now zero-padded |

## 5. Known limits (when interpreting the results)

- **Simulation only.** Friction, cable, motor and structural-mode parameters come from datasheets
  and assumptions; none were calibrated against measurements.
- **The angle measurement is assumed drift-free.** On a real gimbal the inertial angle usually comes
  from gyro integration + accelerometer, and gyro bias leaks into the angle as well. This
  assumption may favor controllers with integral action (PID, LQI).
- **Body motion reaches the gimbal only through friction and the cable.** Torques from mass
  imbalance and linear acceleration are not in the model.
- **E4 and E7 are single-axis.** The 3-axis model (E6) does not have L4 and L5 yet.
- **Disturbance data comes from two flights.** Other vehicles and flight types could change the
  result.
- **Tuning is local.** Nelder–Mead is a local method; the starting points are the values used in
  E2–E4.
