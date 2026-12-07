"""E4 — Monte Carlo robustness test with real flight data.

Disturbance: body angular rate from open PX4 flight logs (sensor_combined.gyro_rad, ~200 Hz),
airborne part only. Body motion reaches the gimbal through friction and the cable
(L4); all imperfections on (L5). Controllers are designed on the nominal model;
in each run the "true" system is randomly perturbed:

    inertia ×U(0.8, 1.2), Coulomb and cable ×U(0.5, 1.5), gyro bias U(0, 1) °/s,
    angle noise ×U(0.5, 2), structural mode U(112, 188) Hz, delay {0, 1, 2} samples,
    random 10 s window from the flight, random axis (roll or pitch).

The same random system is applied to all four controllers (paired comparison).
Each flight log in data/px4/ is tested separately (LOGS dict).

Data: logs.px4.io (CC-BY PX4), details in data/px4/README.md.
Run:  python experiments/e4_px4_montecarlo.py [--runs 150]   (runs per log)
"""
from __future__ import annotations

import argparse
import csv
import math
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import welch

from loslab import AxisParams, LQRController
from loslab.realism import level
from loslab.realistic import (DiscreteLQG, DiscreteLQR, DiscretePID, NotchFiltered,
                              rms_after, simulate_realistic)
from loslab.ulog import BaseMotion, airborne_window, body_rates

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "px4"
TAB, FIG = ROOT / "results" / "tables", ROOT / "results" / "figures"
LOGS = {   # log id -> short name in figures
    "b4acb0dc-7d15-4e4c-a7d1-03f609f2ef5a": "Flight A: calm (FMU-V4, 11 min)",
    "512c05ec-b926-40a3-8d36-44e58e537bf8": "Flight B: aggressive (MICOAIR H743, 2 min)",
}
LOG_COLORS = ["#257de0", "#f47230"]

T_WIN, DT = 10.0, 2e-4
P_NOM = AxisParams()
K = LQRController.design(P_NOM).K
NAMES = ["PID + notch", "LQR + notch", "LQG + notch", "LQG (no notch)"]
COLORS = {"PID + notch": "#257de0", "LQR + notch": "#f47230", "LQG + notch": "#00b894",
          "LQG (no notch)": "#f2a600"}


def load_gyro(log_id):
    """Cache first (ships with the repo), otherwise built from the .ulg file."""
    cache = DATA / f"{log_id}_gyro_airborne.npz"
    if cache.exists():
        z = np.load(cache)
        return z["t"].astype(float), z["w"].astype(float)
    ulgs = list(DATA.glob(f"{log_id}*.ulg")) + list(ROOT.parent.glob(f"{log_id}*.ulg"))
    if not ulgs:
        raise FileNotFoundError(f"{log_id}.ulg not found; put it in data/px4/.")
    t, w, _ = body_rates(ulgs[0])
    a, b = airborne_window(ulgs[0])
    i = (t >= a) & (t <= b)
    DATA.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(cache, t=(t[i] - a).astype(np.float32), w=w[i].astype(np.float32))
    return t[i] - a, w[i]


def make(name, p, c):
    notch = lambda inner: NotchFiltered(inner, 150.0, zeta_p=1.5)
    return {"PID + notch": lambda: notch(DiscretePID(K)),
            "LQR + notch": lambda: notch(DiscreteLQR(K)),
            "LQG + notch": lambda: notch(DiscreteLQG(K, P_NOM, c)),
            "LQG (no notch)": lambda: DiscreteLQG(K, P_NOM, c)}[name]()


def sample(i, t_end):
    rng = np.random.default_rng(1000 + i)    # same i -> same random system for every flight
    base = level(5)
    c = replace(base,
                coulomb=base.coulomb * rng.uniform(0.5, 1.5),
                cable_k=base.cable_k * rng.uniform(0.5, 1.5),
                gyro_bias=rng.uniform(0.0, 1.0),
                angle_noise=base.angle_noise * rng.uniform(0.5, 2.0),
                flex_freq=rng.uniform(112, 188),
                delay_steps=int(rng.integers(0, 3)),
                base_rate_amp=0.0)
    p = AxisParams(J=P_NOM.J * rng.uniform(0.8, 1.2), b=P_NOM.b)
    return {"run": i, "J": p.J, "coulomb": c.coulomb, "cable_k": c.cable_k,
            "gyro_bias": c.gyro_bias, "flex_freq": c.flex_freq, "delay": c.delay_steps,
            "start": rng.uniform(5, t_end - T_WIN - 5), "axis": int(rng.integers(0, 2)),
            "_p": p, "_c": c}


_G = {}


def _init(data):
    _G.update(data)


def run_one(job):
    log_id, i = job
    t, w = _G[log_id]
    s = sample(i, t[-1])
    bm = BaseMotion(t, w[:, s["axis"]], s["start"], T_WIN, DT)
    out = {"log": log_id, **{k: v for k, v in s.items() if not k.startswith("_")}}
    for name in NAMES:
        r = simulate_realistic(s["_p"], s["_c"], make(name, s["_p"], s["_c"]), lambda t: 0.0,
                               t_end=T_WIN, dt=DT, seed=i, base_motion=bm)
        out[name] = rms_after(r)
    return out


def plot_psd(data):
    fig, ax = plt.subplots(figsize=(10, 4))
    fmax = 0
    for (log_id, (t, w)), col in zip(data.items(), LOG_COLORS):
        fs = 1 / np.median(np.diff(t))
        tu = np.arange(t[0], t[-1], 1 / fs)                     # resample on a uniform grid
        wu = np.stack([np.interp(tu, t, w[:, k]) for k in range(2)], axis=1)
        f, P = welch(np.degrees(wu), fs=fs, nperseg=2048, axis=0)
        ax.semilogy(f, P.mean(axis=1), color=col, lw=1.5, label=LOGS[log_id])
        fmax = max(fmax, fs / 2)
    ax.set(xlabel="Frequency [Hz]", ylabel="PSD [(°/s)²/Hz]", xlim=(0, fmax))
    ax.set_title("PX4 flight logs: body angular-rate spectrum (mean of roll and pitch, airborne)",
                 loc="left", fontsize=11, color="#222222")
    ax.legend(frameon=False)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    ax.grid(color="#eeeeee")
    fig.tight_layout()
    fig.savefig(FIG / "e4_px4_psd.png", dpi=150)


def plot_mc(all_rows):
    logs = list(dict.fromkeys(r["log"] for r in all_rows))
    fig, axes = plt.subplots(1, len(logs), figsize=(7.5 * len(logs), 4.8), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, log_id in zip(axes, logs):
        rows = [r for r in all_rows if r["log"] == log_id]
        _mc_panel(ax, rows, LOGS[log_id])
    fig.tight_layout()
    fig.savefig(FIG / "e4_montecarlo.png", dpi=150)


def _mc_panel(ax, rows, title):
    rng = np.random.default_rng(0)
    vmax = max((r[n] for r in rows for n in NAMES if math.isfinite(r[n])), default=1.0)
    for j, name in enumerate(NAMES):
        v = np.array([r[name] for r in rows])
        ok = np.isfinite(v)
        y = j + rng.uniform(-0.25, 0.25, ok.sum())
        ax.scatter(v[ok], y, s=10, color=COLORS[name], alpha=0.55, lw=0)
        lines = []
        if ok.any():
            med = np.median(v[ok])
            ax.plot([med, med], [j - 0.32, j + 0.32], color="#222222", lw=2)
            lines += [f"median {med:.4f}°", f"p95: {np.percentile(v[ok], 95):.4f}°"]
        n_bad = int((~ok).sum())
        if n_bad:
            lines.append(f"target lost: {n_bad}/{len(v)}")
        ax.annotate("\n".join(lines), (vmax * 1.6, j), va="center", fontsize=8,
                    color="#dc3c3d" if n_bad else "#333333")
    ax.set_xscale("log")
    ax.set_yticks(range(len(NAMES)), NAMES)
    ax.invert_yaxis()
    ax.set_xlabel("RMS LOS error [°] (log scale)", color="#333333")
    ax.set_title(f"{title}\n{len(rows)} random systems", loc="left", fontsize=10.5,
                 color="#222222")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    ax.grid(axis="x", color="#eeeeee", which="both")
    ax.set_xlim(ax.get_xlim()[0], vmax * 40)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=150, help="runs per flight")
    ap.add_argument("--plot-only", action="store_true",
                    help="redraw the figures from results/tables/e4_montecarlo.csv without re-running")
    args = ap.parse_args()
    if args.plot_only:
        rows = [{k: (float(v) if k in NAMES else v) for k, v in r.items()}
                for r in csv.DictReader((TAB / "e4_montecarlo.csv").open(encoding="utf-8"))]
        plot_psd({log_id: load_gyro(log_id) for log_id in LOGS})
        plot_mc(rows)
        print("Figures:", FIG / "e4_px4_psd.png", FIG / "e4_montecarlo.png")
        return
    data = {}
    for log_id, label in LOGS.items():
        try:
            data[log_id] = load_gyro(log_id)
        except FileNotFoundError as e:
            print("skipped:", e)
            continue
        t, w = data[log_id]
        print(f"{label}: airborne {t[-1]:.0f} s, RMS body rate "
              f"{np.degrees(w[:, :2].std()):.1f} °/s")
    plot_psd(data)
    jobs = [(log_id, i) for log_id in data for i in range(args.runs)]
    with Pool(initializer=_init, initargs=(data,)) as pool:
        rows = []
        for k, r in enumerate(pool.imap_unordered(run_one, jobs), 1):
            rows.append(r)
            if k % 25 == 0:
                print(f"  {k}/{len(jobs)}", flush=True)
    rows.sort(key=lambda r: (list(LOGS).index(r["log"]), r["run"]))
    TAB.mkdir(parents=True, exist_ok=True)
    with (TAB / "e4_montecarlo.csv").open("w", newline="", encoding="utf-8") as fh:
        wr = csv.DictWriter(fh, fieldnames=rows[0].keys())
        wr.writeheader()
        wr.writerows(rows)
    summary = []
    for log_id in data:
        print(f"\n{LOGS[log_id]}")
        sub = [r for r in rows if r["log"] == log_id]
        for name in NAMES:
            v = np.array([r[name] for r in sub])
            ok = np.isfinite(v)
            row = {"log": LOGS[log_id], "controller": name, "unstable": int((~ok).sum()),
                   "runs": len(v), "median_deg": float(np.median(v[ok])) if ok.any() else math.inf,
                   "p95_deg": float(np.percentile(v[ok], 95)) if ok.any() else math.inf,
                   "worst_deg": float(v[ok].max()) if ok.any() else math.inf}
            summary.append(row)
            print(f"  {name:<16} lost {row['unstable']:>3}/{row['runs']}  median "
                  f"{row['median_deg']:.4f}°  p95 {row['p95_deg']:.4f}°  worst {row['worst_deg']:.4f}°")
    with (TAB / "e4_summary.csv").open("w", newline="", encoding="utf-8") as fh:
        wr = csv.DictWriter(fh, fieldnames=summary[0].keys())
        wr.writeheader()
        wr.writerows(summary)
    plot_mc(rows)


if __name__ == "__main__":
    main()
