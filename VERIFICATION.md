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
| Browser simulator (JavaScript) | The JS core inside `docs/index.html` is run with Node.js on 30 noise-free cases (5 controllers × 6 layer combinations, incl. the E7-tuned ones) and compared with Python; the tuned parameters in the JS are checked against the E7 results | Largest relative difference 2.4e-7 | `tests/test_web_parity.py` |

## 2. Consistency with control theory (independent of the simulation)

| Check | Expected | Result | Evidence |
| --- | --- | --- | --- |
| Classical LQR margin guarantee | Phase margin ≥ 60°, infinite gain margin in continuous time | At 0.1 ms sampling PM = 86.5°, GM = ∞ | `tests/test_analysis.py::test_lqr_classical_margin_guarantee` |
| Delay shrinks the margins | PM should fall as delay grows | 1 kHz/0: 58.5° → 500 Hz/1: 40.7° → 500 Hz/2: 22.5° | `test_margins_shrink_with_delay`, `results/tables/e7_margins.csv` |
| Linear analysis = simulation | The stability limit predicted by the analysis should also appear in simulation | At 500 Hz the analysis gives PM = 0.2° at 4 samples of delay (marginal) and −19° at 5. Simulation: stable at 4, diverges at 5 | `test_loop_gain_matches_simulation_crossover`, README |
| Gyro bias and integral action | Integral action should remove the constant offset caused by bias | LQI error below half of LQR's | `test_lqi_removes_gyro_bias_offset` |
| LQG bias estimation | The Kalman filter should find the bias | Estimate within ±20% of the true value | `test_lqg_estimates_gyro_bias` |
| Exact process-noise discretization | Van Loan result equals a fine numerical integral | Agrees to 1e-6; the angle term the shortcut drops is non-zero | `test_van_loan_matches_fine_euler_sum` |
| Covariance stays valid | P symmetric and positive definite after 20 000 updates | Holds (Joseph form) | `test_lqg_covariance_stays_symmetric_psd` |
| LQG sees the real torque | With a command the slew limit cannot follow, the torque fed to the LQG stays below it | Holds | `test_feed_applied_sees_slew_limited_torque` |

## 3. Experiment design

- **Controlled randomness:** every scenario has a fixed seed; the same seed gives the same result
  (`test_noise_is_reproducible_with_seed`). In the Monte Carlo the same random system is applied
  to all controllers (paired comparison).
- **Separate tuning and testing (E7):** controllers were tuned on 18 training scenarios, and
  results were measured on 260 unseen test scenarios (the random systems of E4 + 60 new sine
  scenarios).
- **Equal tuning budget:** 61 objective evaluations per controller; the restart improved PID, LQR
  and LQI by at most 1.2% and LQG by up to 4.5%, so LQG is the least converged of the four.
- **Stability margin constraint:** tuning for performance alone lowered the margins (LQG: PM 23° at
  500 Hz with 1 sample of delay, 5° with 2). A second tuning was therefore run with PM ≥ 35°, GM ≥ 6 dB;
  the main results are reported with this constrained version.

## 4. Errors found and fixed along the way

The best evidence that something was "checked" is that the check caught something.

| What | How it was noticed | Fix |
| --- | --- | --- |
| The assumption "LQR will show its advantage in 3 axes" | E6: MIMO LQR came out identical to per-axis LQR (coupling ratio up to 0.80) | Claim retracted in the README; explanation added (K_θ = √(Q/R)·I) |
| The PID in E2–E4 was really LQR + integral | Code review | In E7 the PID is tuned independently over its three gains |
| The LQG prediction step did not know its own delay | Code review | E7 uses `feed_applied=True`: the command actually applied is fed to the filter |
| LQG told the wrong torque (v0.8) | External code review: with `feed_applied=True` the LQG got the delayed, clipped command, but not the slew limit | It now gets the mean torque actually delivered. E7 re-tuned and re-tested; LQG improved, and the v0.8 margin conclusion (0.14° tail) was rewritten because most of that tail came from this mismatch |
| Approximate process-noise covariance (v0.8) | External code review: `Qd ≈ G·Qc·Gᵀ·Ts` | Exact Van Loan discretization + Joseph-form update, in Python and JS; all LQG results re-run |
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
