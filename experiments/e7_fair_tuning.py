"""E7 — Fair comparison: each controller is tuned on its own and measured on a separate test set.

In E2–E4 the PID took its P and D gains from the LQR, and the LQG Kalman filter was tuned
once for the sine disturbance and left there. This experiment closes both gaps:

1. All four controllers are tuned over their own parameters (all with the same wide notch):
     PID  : kp, ki, kd                      (independent of LQR)
     LQR  : Q = diag(q_θ, q_ω)              (R = 0.1 fixed; only the ratio matters)
     LQI  : Q = diag(q_∫, q_θ, q_ω)         (LQR with integral action)
     LQG  : q_θ, q_ω + Kalman disturbance and bias random-walk noise
2. Tuning is done on TRAINING scenarios (18 scenarios: 6 calm flight, 6 aggressive flight, 6 sine;
   the system is randomly perturbed in each). Objective: geometric mean of the RMS LOS error
   (loss of control = 2°). Method: Nelder–Mead in log-parameter space, equal budget for every
   controller (61 evaluations, with one restart); the same scenarios are reused in every
   evaluation (common random numbers). Tuning uses a 0.5 ms step, testing a 0.2 ms step.
3. Results are measured on TEST scenarios NEVER used in training: the random systems of E4
   (first 100 per flight) + 60 new sine scenarios.
4. The LQG is told its own delay (simulate_realistic(feed_applied=True)); this
   setting is applied identically to all controllers.
5. Controllers with integral action (PID, LQI) use conditional integration (clamping anti-windup):
   while the command sits at the torque limit, the integral does not grow in the direction that
   deepens saturation. Without it, in the first tuning round the tuned PID showed errors up to 3°
   in 8/60 sine test scenarios because of integrator windup under saturation; hence the fix.

Run:
  python experiments/e7_fair_tuning.py tune     # ~10 min, 2 cores
  python experiments/e7_fair_tuning.py test     # ~20 min
  python experiments/e7_fair_tuning.py margins  # linear gain/phase margins
  python experiments/e7_fair_tuning.py plot
"""
from __future__ import annotations

import csv
import json
import math
import sys
import time
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

from loslab import AxisParams, LQRController, LQRWeights
from loslab.controllers import lqi_gain
from loslab.realism import level
from loslab.realistic import (DiscreteLQG, DiscreteLQI, DiscreteLQR, DiscretePID,
                              NotchFiltered, rms_after, simulate_realistic)
from loslab.ulog import BaseMotion

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from experiments.e4_px4_montecarlo import LOGS, load_gyro, sample as e4_sample  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
TAB, FIG = ROOT / "results" / "tables", ROOT / "results" / "figures"
PARAMS_FILE = TAB / "e7_tuned_params.json"
PARAMS_FILE_C = TAB / "e7_tuned_params_constrained.json"
DT = 2e-4                      # test step (same as E4)
DT_TUNE = 5e-4                 # tuning step: 2.5× faster, results agree to 3 digits (see README)
N_TRAIN = 18
U_INT_MAX = 0.025              # anti-windup: motor torque limit known to the controller [N·m]
LOST = 2.0                     # penalty in the objective for loss of control (>30°) [°]
P_NOM = AxisParams()
K_NOM = LQRController.design(P_NOM).K.ravel()
LOG_IDS = list(LOGS)

# ------------------------------------------------------------------ controllers
START = {   # starting points = values used in E2–E4
    "PID": [K_NOM[0], 3.0 * K_NOM[0], K_NOM[1]],
    "LQR": [100.0, 1.0],
    "LQI": [1000.0, 100.0, 1.0],
    "LQG": [100.0, 1.0, 0.02, 1e-3],
}
PARAM_NAMES = {
    "PID": ["kp", "ki", "kd"],
    "LQR": ["q_th", "q_w"],
    "LQI": ["q_int", "q_th", "q_w"],
    "LQG": ["q_th", "q_w", "dist_sigma", "bias_rw"],
}


def build(kind, x, c):
    """kind + parameter vector (natural units) -> notched controller."""
    if kind == "PID":
        inner = DiscretePID.from_gains(*x, u_max=U_INT_MAX)
    elif kind == "LQR":
        K = LQRController.design(P_NOM, LQRWeights(Q=np.diag(x))).K
        inner = DiscreteLQR(K)
    elif kind == "LQI":
        inner = DiscreteLQI(lqi_gain(P_NOM, *x), u_max=U_INT_MAX)
    else:
        K = LQRController.design(P_NOM, LQRWeights(Q=np.diag(x[:2]))).K
        inner = DiscreteLQG(K, P_NOM, c, dist_sigma=x[2], bias_rw=x[3])
    return NotchFiltered(inner, 150.0, zeta_p=1.5)


def analysis_params(kind, x):
    """Controller parameters for the linear analysis (loslab.analysis)."""
    if kind == "PID":
        return {"kp": x[0], "ki": x[1], "kd": x[2]}
    if kind == "LQR":
        return {"K": LQRController.design(P_NOM, LQRWeights(Q=np.diag(x))).K.ravel()}
    if kind == "LQI":
        return {"K": lqi_gain(P_NOM, *x)}
    return {"K": LQRController.design(P_NOM, LQRWeights(Q=np.diag(x[:2]))).K.ravel(),
            "dist_sigma": x[2], "bias_rw": x[3]}


PM_MIN, GM_MIN = 35.0, 6.0      # margin constraint: at 500 Hz sampling + 1-sample delay (nominal L3)


def nominal_margins(kind, x, Ts=2e-3, d=1):
    from loslab.analysis import loop_gain, margins
    f = np.logspace(-1, np.log10(0.499 / Ts), 1500)
    noise = {"s_th": 0.01 * math.pi / 180, "s_w": 0.005 * math.sqrt(1 / Ts) * math.pi / 180}
    return margins(loop_gain(kind, analysis_params(kind, x), P_NOM, Ts, d, f, lqg_noise=noise), f)


def margin_penalty(kind, x):
    """1 if no constraint is violated; otherwise a penalty that multiplies the objective as the violation grows."""
    m = nominal_margins(kind, x)
    pm = float(m.pm_deg) if math.isfinite(m.pm_deg) else 90.0
    gm = float(m.gm_db) if math.isfinite(m.gm_db) else 40.0
    v = max(0.0, (PM_MIN - pm) / PM_MIN) + max(0.0, (GM_MIN - gm) / GM_MIN)
    return 10 ** (3 * v), pm, gm


# ------------------------------------------------------------------ senaryolar
def random_system(rng):
    base = level(5)
    c = replace(base,
                coulomb=base.coulomb * rng.uniform(0.5, 1.5),
                cable_k=base.cable_k * rng.uniform(0.5, 1.5),
                gyro_bias=rng.uniform(0.0, 1.0),
                angle_noise=base.angle_noise * rng.uniform(0.5, 2.0),
                flex_freq=rng.uniform(112, 188),
                delay_steps=int(rng.integers(0, 3)))
    p = AxisParams(J=P_NOM.J * rng.uniform(0.8, 1.2), b=P_NOM.b)
    return p, c


def train_scenarios():
    out = []
    for i in range(N_TRAIN):
        rng = np.random.default_rng(5000 + i)
        p, c = random_system(rng)
        kind = ("A", "B", "sine")[i % 3]
        scn = {"id": f"train{i}", "kind": kind, "p": p, "seed": 5000 + i, "T": 5.0, "dt": DT_TUNE}
        if kind == "sine":
            f = rng.uniform(0.5, 5.0)
            scn.update(c=replace(c, base_rate_amp=10.0), amp=0.02 * rng.uniform(0.3, 0.9), f=f)
        else:
            log_id = LOG_IDS[0] if kind == "A" else LOG_IDS[1]
            scn.update(c=replace(c, base_rate_amp=0.0), log=log_id, axis=int(rng.integers(0, 2)),
                       u_start=rng.uniform(0, 1))
        out.append(scn)
    return out


def test_scenarios(n_flight=100, n_sine=60):
    out = []
    for log_id in LOG_IDS:
        for i in range(n_flight):
            out.append({"id": f"{log_id[:8]}-{i}", "kind": "A" if log_id == LOG_IDS[0] else "B",
                        "e4_run": i, "log": log_id, "T": 10.0, "seed": i})
    for i in range(n_sine):
        rng = np.random.default_rng(9000 + i)
        p, c = random_system(rng)
        out.append({"id": f"sine{i}", "kind": "sine", "p": p, "c": replace(c, base_rate_amp=10.0),
                    "amp": 0.02 * rng.uniform(0.3, 0.9), "f": rng.uniform(0.5, 5.0),
                    "seed": 9000 + i, "T": 5.0})
    return out


_DATA = {}


def _init():
    for log_id in LOG_IDS:
        _DATA[log_id] = load_gyro(log_id)


def run(scn, kind, x):
    """Run one scenario with one controller -> RMS LOS [°] (lost: inf)."""
    if "e4_run" in scn:                                   # test: same random system as E4
        t, w = _DATA[scn["log"]]
        s = e4_sample(scn["e4_run"], t[-1])
        p, c = s["_p"], s["_c"]
        bm, dist, bf = True, (lambda tt: 0.0), 2.0
    elif scn["kind"] == "sine":
        p, c = scn["p"], scn["c"]
        a, wf = scn["amp"], 2 * math.pi * scn["f"]
        dist, bm, bf = (lambda tt: a * math.sin(wf * tt)), None, scn["f"]
    else:
        t, w = _DATA[scn["log"]]
        p, c = scn["p"], scn["c"]
        start = 2 + scn["u_start"] * (t[-1] - scn["T"] - 4)
        bm, dist, bf = True, (lambda tt: 0.0), 2.0
    dt = scn.get("dt", DT)
    if "e4_run" in scn:
        bm = BaseMotion(t, w[:, s["axis"]], s["start"], scn["T"], dt)
    elif bm is not None:
        bm = BaseMotion(t, w[:, scn["axis"]], start, scn["T"], dt)
    r = simulate_realistic(p, c, build(kind, x, c), dist, base_freq=bf, t_end=scn["T"], dt=dt,
                           seed=scn["seed"], base_motion=bm, feed_applied=True)
    return rms_after(r)


def _job(args):
    scn, kind, x = args
    return run(scn, kind, x)


def objective_value(vals):
    v = np.array([LOST if not math.isfinite(x) else min(x, LOST) for x in vals])
    return float(np.exp(np.mean(np.log(v))))


# ------------------------------------------------------------------ tuning
def tune(max_fev=35, restart_fev=25, constrained=False):
    """Equal budget per controller: 1 + 35 evaluations (simplex 0.5 decades), then a
    25-evaluation restart from the best point with a smaller simplex (0.15 decades)."""
    scns = train_scenarios()
    result, history = {}, []
    with Pool(initializer=_init) as pool:
        for kind in ("PID", "LQR", "LQI", "LQG"):
            x0 = np.log10(START[kind])
            n_eval = [0]

            def f(z):
                x = list(10 ** np.asarray(z))
                vals = pool.map(_job, [(s, kind, x) for s in scns])
                J = objective_value(vals)
                pen, pm, gm = margin_penalty(kind, x) if constrained else (1.0, math.nan, math.nan)
                n_eval[0] += 1
                history.append({"controller": kind, "eval": n_eval[0], "objective_deg": J * pen,
                                "rms_geomean_deg": J, "PM_deg": pm, "GM_dB": gm,
                                **{n: v for n, v in zip(PARAM_NAMES[kind], x)}})
                J = J * pen
                print(f"  {kind} #{n_eval[0]:>2}  J = {J:.5f}°  PM {pm:.1f}° GM {gm:.1f} dB  " +
                      "  ".join(f"{n}={v:.4g}" for n, v in zip(PARAM_NAMES[kind], x)), flush=True)
                return J

            t0 = time.time()
            J0 = f(x0)
            simplex = np.array([x0] + [x0 + 0.5 * e for e in np.eye(len(x0))])
            res = minimize(f, x0, method="Nelder-Mead",
                           options={"maxfev": max_fev, "initial_simplex": simplex,
                                    "xatol": 0.02, "fatol": 1e-4})
            simplex2 = np.array([res.x] + [res.x + 0.15 * e for e in np.eye(len(x0))])
            res2 = minimize(f, res.x, method="Nelder-Mead",
                            options={"maxfev": restart_fev, "initial_simplex": simplex2,
                                     "xatol": 0.01, "fatol": 1e-5})
            if res2.fun < res.fun:
                res = res2
            best = list(10 ** res.x)
            result[kind] = {"start": START[kind], "tuned": best, "names": PARAM_NAMES[kind],
                            "J_start": J0, "J_tuned": float(res.fun), "n_eval": n_eval[0],
                            "seconds": round(time.time() - t0)}
            print(f"{kind}: J {J0:.5f}° -> {res.fun:.5f}°  ({n_eval[0]} evaluations)\n", flush=True)
            out_file = PARAMS_FILE_C if constrained else PARAMS_FILE
            out_file.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    hist_file = TAB / ("e7_tuning_history_constrained.csv" if constrained else "e7_tuning_history.csv")
    with hist_file.open("w", newline="", encoding="utf-8") as fh:
        keys = sorted({k for h in history for k in h}, key=lambda k: (k not in ("controller", "eval", "objective_deg"), k))
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(history)


# ------------------------------------------------------------------ test
def test(which="main"):
    if which == "main":
        tuned = json.loads(PARAMS_FILE.read_text(encoding="utf-8"))
        variants = [(f"{k} (initial)", k, START[k]) for k in ("PID", "LQR", "LQG")]
        variants += [(f"{k} (tuned)", k, tuned[k]["tuned"]) for k in ("PID", "LQR", "LQI", "LQG")]
        out_csv = TAB / "e7_test.csv"
    else:
        tuned = json.loads(PARAMS_FILE_C.read_text(encoding="utf-8"))
        variants = [(f"{k} (margin-constrained)", k, tuned[k]["tuned"]) for k in ("PID", "LQR", "LQI", "LQG")]
        out_csv = TAB / "e7_test_constrained.csv"
    scns = test_scenarios()
    jobs = [(s, kind, x) for s in scns for (_, kind, x) in variants]
    t0 = time.time()
    with Pool(initializer=_init) as pool:
        vals = []
        for k, v in enumerate(pool.imap(_job, jobs, chunksize=4), 1):
            vals.append(v)
            if k % 200 == 0:
                print(f"  {k}/{len(jobs)}  ({time.time() - t0:.0f} s)", flush=True)
    rows = []
    for si, s in enumerate(scns):
        row = {"scenario": s["id"], "kind": s["kind"]}
        for vi, (name, _, _) in enumerate(variants):
            row[name] = vals[si * len(variants) + vi]
        rows.append(row)
    with out_csv.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    summarize(rows, [v[0] for v in variants],
              TAB / ("e7_summary.csv" if which == "main" else "e7_summary_constrained.csv"))


def summarize(rows, names, out_file=None):
    out = []
    for kind, label in (("A", "Calm flight"), ("B", "Aggressive flight"), ("sine", "Sine")):
        sub = [r for r in rows if r["kind"] == kind]
        for n in names:
            v = np.array([float(r[n]) for r in sub])
            ok = np.isfinite(v)
            out.append({"set": label, "controller": n, "n": len(v), "lost": int((~ok).sum()),
                        "median_deg": float(np.median(v[ok])), "p95_deg": float(np.percentile(v[ok], 95)),
                        "geomean_deg": objective_value(v)})
            print(f"{label:<13} {n:<16} lost {out[-1]['lost']:>3}/{len(v)}  median {out[-1]['median_deg']:.4f}°  "
                  f"p95 {out[-1]['p95_deg']:.4f}°  geomean {out[-1]['geomean_deg']:.4f}°", flush=True)
    with (out_file or TAB / "e7_summary.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=out[0].keys())
        w.writeheader()
        w.writerows(out)
    return out


# ------------------------------------------------------------------ stability margins
def margins_table():
    """Linear gain/phase margins of the tuned and initial controllers (nominal rigid plant)."""
    from loslab.analysis import loop_gain, margins
    tuned = json.loads(PARAMS_FILE.read_text(encoding="utf-8"))
    noise = lambda Ts: {"s_th": 0.01 * DEG_, "s_w": 0.005 * math.sqrt(1 / Ts) * DEG_}
    rows = []
    srcs = [("initial", START), ("tuned", {k: v["tuned"] for k, v in tuned.items()})]
    if PARAMS_FILE_C.exists():
        srcs.append(("margin-constrained", {k: v["tuned"] for k, v in json.loads(PARAMS_FILE_C.read_text(encoding="utf-8")).items()}))
    for label, src in srcs:
        for kind in ("PID", "LQR", "LQI", "LQG"):
            if kind not in src:
                continue
            x = src[kind]
            if kind == "PID":
                prm = {"kp": x[0], "ki": x[1], "kd": x[2]}
            elif kind == "LQR":
                prm = {"K": LQRController.design(P_NOM, LQRWeights(Q=np.diag(x))).K.ravel()}
            elif kind == "LQI":
                prm = {"K": lqi_gain(P_NOM, *x)}
            else:
                prm = {"K": LQRController.design(P_NOM, LQRWeights(Q=np.diag(x[:2]))).K.ravel(),
                       "dist_sigma": x[2], "bias_rw": x[3]}
            for Ts, d in ((1e-3, 0), (2e-3, 1), (2e-3, 2)):
                f = np.logspace(-1, np.log10(0.499 / Ts), 5000)
                m = margins(loop_gain(kind, prm, P_NOM, Ts, d, f, lqg_noise=noise(Ts)), f)
                rows.append({"controller": f"{kind} ({label})", "Ts_ms": Ts * 1e3, "delay": d,
                             "GM_dB": round(m.gm_db, 2), "PM_deg": round(float(m.pm_deg), 1),
                             "f_c_Hz": round(float(m.f_c), 1), "delay_margin_ms": round(float(m.delay_margin_ms), 2)})
                print(rows[-1], flush=True)
    with (TAB / "e7_margins.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


DEG_ = math.pi / 180


# ------------------------------------------------------------------ figures
def plot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = list(csv.DictReader((TAB / "e7_test.csv").open(encoding="utf-8")))
    cfile = TAB / "e7_test_constrained.csv"
    if cfile.exists():
        extra = {r["scenario"]: r for r in csv.DictReader(cfile.open(encoding="utf-8"))}
        for r in rows:
            r.update({k: v for k, v in extra[r["scenario"]].items() if k not in ("scenario", "kind")})
    names = [k for k in rows[0] if k not in ("scenario", "kind")]
    off = {"initial": -0.24, "tuned": 0.0, "margin-constrained": 0.24}
    order = ["PID", "LQR", "LQI", "LQG"]
    cols = {"PID": "#257de0", "LQR": "#f47230", "LQI": "#f2a600", "LQG": "#00b894"}
    sets = (("A", "Calm flight (100 test systems)"), ("B", "Aggressive flight (100)"), ("sine", "Sine disturbance (60)"))
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.6), sharey=True)
    for ax, (kind, title) in zip(axes, sets):
        sub = [r for r in rows if r["kind"] == kind]
        for j, ctl in enumerate(order):
            for name in [n for n in names if n.startswith(ctl + " ")]:
                v = np.array([float(r[name]) for r in sub])
                ok = np.isfinite(v)
                tag = name[name.index("(") + 1:-1]
                y = j + off[tag]
                med, lo, hi = np.median(v[ok]), np.percentile(v[ok], 10), np.percentile(v[ok], 90)
                ax.plot([lo, hi], [y, y], color=cols[ctl], lw=2, alpha=0.4 if tag == "initial" else 0.9)
                ax.plot(med, y, {"initial": "o", "tuned": "s", "margin-constrained": "D"}[tag], ms=7,
                        color="white" if tag == "initial" else cols[ctl], mec=cols[ctl], mew=2)
                lost = int((~ok).sum())
                txt = f"{med:.4f}°" + (f" · lost {lost}" if lost else "")
                ax.annotate(txt, (hi, y), xytext=(6, 0), textcoords="offset points", va="center",
                            fontsize=7.5, color="#333333")
        ax.set_xscale("log")
        ax.set_title(title, loc="left", fontsize=10.5, color="#222222")
        ax.grid(axis="x", color="#eeeeee", which="both")
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        ax.set_xlabel("RMS LOS error [°]: median, bar p10–p90")
        lo_, hi_ = ax.get_xlim()
        ax.set_xlim(lo_, hi_ * 8)
    axes[0].set_yticks(range(len(order)), order)
    axes[0].invert_yaxis()
    fig.suptitle("E7 — Each controller tuned separately, measured on systems not used in training.  "
                 "Top to bottom in each group: ○ initial  ■ tuned (unconstrained)  ◆ tuned, PM ≥ 35° and GM ≥ 6 dB",
                 x=0.01, ha="left", fontsize=11, color="#222222")
    fig.tight_layout()
    fig.savefig(FIG / "e7_fair_comparison.png", dpi=150)

    hist = list(csv.DictReader((TAB / "e7_tuning_history.csv").open(encoding="utf-8")))
    fig, ax = plt.subplots(figsize=(9, 3.6))
    histc = TAB / "e7_tuning_history_constrained.csv"
    hist_c = list(csv.DictReader(histc.open(encoding="utf-8"))) if histc.exists() else []
    for ctl in order:
        hc = [r for r in hist_c if r["controller"] == ctl]
        if hc:
            Jc = np.minimum.accumulate([float(r["objective_deg"]) for r in hc])
            ax.plot(range(1, len(Jc) + 1), Jc, color=cols[ctl], lw=1.5, ls="--")
        h = [r for r in hist if r["controller"] == ctl]
        if not h:
            continue
        J = np.minimum.accumulate([float(r["objective_deg"]) for r in h])
        ax.plot(range(1, len(J) + 1), J, color=cols[ctl], lw=2, label=ctl)
    ax.set(xlabel="Objective evaluation (Nelder–Mead)", ylabel="Best geomean RMS [°]")
    ax.set_title("Tuning convergence (training scenarios); dashed: margin-constrained (penalized objective)", loc="left", fontsize=11)
    ax.legend(frameon=False)
    ax.grid(color="#eeeeee")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    fig.tight_layout()
    fig.savefig(FIG / "e7_tuning_convergence.png", dpi=150)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "tune-constrained":
        tune(constrained=True)
    elif cmd == "test-constrained":
        test("constrained")
    else:
        {"tune": tune, "test": test, "margins": margins_table, "plot": plot}[cmd]()
