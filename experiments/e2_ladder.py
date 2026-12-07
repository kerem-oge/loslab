"""E2 — Realism ladder and imperfection ablation.

1) Ladder: L0 -> L5, each level adds one imperfection on top of the previous one.
2) Ablation: each imperfection is added to L0 ON ITS OWN.

Each cell is run with N_SEEDS different random seeds (sensor noise, bias sign);
mean ± standard deviation is reported.

Run:      python experiments/e2_ladder.py
Outputs:  results/tables/e2_ladder.csv, results/tables/e2_ablation.csv
          results/figures/e2_ladder.png, results/figures/e2_ablation.png
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from loslab import AxisParams, LQRController, sine
from loslab.realism import LAYERS, LEVEL_NAMES, level, single_layer
from loslab.realistic import (DiscreteLQG, DiscreteLQR, DiscretePID,
                              rms_after, simulate_realistic)

ROOT = Path(__file__).resolve().parents[1]
TAB = ROOT / "results" / "tables"
FIG = ROOT / "results" / "figures"

N_SEEDS = 5
DIST_AMP, DIST_FREQ = 0.02, 2.0          # E1'deki orta frekans
CONTROLLERS = ["PID", "LQR", "LQG"]
# Default validated palette, categorical slots 1-3 (fixed order)
COLORS = {"PID": "#257de0", "LQR": "#f47230", "LQG": "#00b894"}
MARKERS = {"PID": "o", "LQR": "s", "LQG": "^"}


def make(name, K, p, c):
    return {"PID": DiscretePID(K), "LQR": DiscreteLQR(K), "LQG": DiscreteLQG(K, p, c)}[name]


def run_cell(p, K, c, ctrl_name):
    rms, hf, sat, n_div = [], [], [], 0
    for seed in range(N_SEEDS):
        r = simulate_realistic(p, c, make(ctrl_name, K, p, c),
                               sine(DIST_AMP, DIST_FREQ), base_freq=DIST_FREQ, seed=seed)
        if r.diverged:
            n_div += 1
            continue
        rms.append(rms_after(r))
        hf.append(r.u_hf_rms())
        sat.append(r.sat_frac)
    ok = len(rms) > 0
    return {
        "rms_mean": float(np.mean(rms)) if ok else math.inf,
        "rms_std": float(np.std(rms)) if ok else math.nan,
        "u_hf_rms": float(np.mean(hf)) if ok else math.inf,
        "sat_pct": 100 * float(np.mean(sat)) if ok else math.nan,
        "diverged": f"{n_div}/{N_SEEDS}",
    }


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def fmt(row):
    if math.isinf(row["rms_mean"]):
        return f"UNSTABLE ({row['diverged']})"
    return (f"{row['rms_mean']:.4f} ± {row['rms_std']:.4f}°  "
            f"saturated {row['sat_pct']:.0f}%  HF torque {row['u_hf_rms']*1e3:.2f} mN·m")


def run():
    p = AxisParams()
    K = LQRController.design(p).K

    ladder = []
    for n, lvl in enumerate(LEVEL_NAMES):
        c = level(n)
        for name in CONTROLLERS:
            row = {"level": lvl, "controller": name, **run_cell(p, K, c, name)}
            ladder.append(row)
            print(f"{lvl:<22} {name}  {fmt(row)}")
    write_csv(TAB / "e2_ladder.csv", ladder)

    print()
    base = {r["controller"]: r["rms_mean"] for r in ladder if r["level"] == LEVEL_NAMES[0]}
    ablation = []
    for lay in LAYERS:
        c = single_layer(lay)
        for name in CONTROLLERS:
            row = {"layer": lay, "controller": name, **run_cell(p, K, c, name)}
            row["ratio_vs_L0"] = row["rms_mean"] / base[name]
            ablation.append(row)
            print(f"L0 + {lay:<20} {name}  {fmt(row)}")
    write_csv(TAB / "e2_ablation.csv", ablation)

    plot_ladder(ladder)
    plot_ablation(ablation)
    return ladder, ablation


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.spines["left"].set_color("#bbbbbb")
    ax.spines["bottom"].set_color("#bbbbbb")
    ax.tick_params(colors="#555555")
    ax.grid(axis="y", color="#eeeeee", lw=0.8)
    ax.set_axisbelow(True)


def plot_ladder(rows):
    fig, ax = plt.subplots(figsize=(10, 5))
    x = np.arange(len(LEVEL_NAMES))
    for name in CONTROLLERS:
        r = [row for row in rows if row["controller"] == name]
        m = np.array([q["rms_mean"] for q in r])
        s = np.array([q["rms_std"] for q in r])
        ok = np.isfinite(m)
        ax.errorbar(x[ok], m[ok], yerr=s[ok], color=COLORS[name], marker=MARKERS[name],
                    ms=8, lw=2, capsize=3, label=name, mec="white", mew=1.5)
        last = np.where(ok)[0][-1]
        ax.annotate(name, (x[last], m[last]), xytext=(10, 0), textcoords="offset points",
                    va="center", fontsize=10, color="#333333")
        for xi in x[~ok]:
            ax.annotate("unstable", (xi, ax.get_ylim()[1]), ha="center", fontsize=9,
                        color="#333333")
    ax.set_xticks(x, [n.replace(" ", "\n", 1) for n in LEVEL_NAMES], fontsize=9)
    ax.set_ylabel("RMS LOS error [°]", color="#333333")
    ax.set_ylim(bottom=0)
    ax.set_title("Realism ladder: each level adds one imperfection to the previous one\n"
                 f"single axis, {DIST_FREQ:.0f} Hz sine disturbance, {N_SEEDS} seeds (mean ± std)",
                 fontsize=11, color="#222222", loc="left")
    ax.legend(frameon=False, loc="upper left")
    ax.annotate("L5 note: when flexibility is added to the ideal model\n"
                "on its own, all three controllers go unstable (see ablation).",
                (0.99, 0.62), xycoords="axes fraction", ha="right", fontsize=8.5,
                color="#555555")
    _style(ax)
    fig.tight_layout()
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "e2_ladder.png", dpi=150)


def plot_ablation(rows):
    layers = list(LAYERS)
    fig, ax = plt.subplots(figsize=(10, 5))
    h = 0.26
    finite = [r["ratio_vs_L0"] for r in rows if math.isfinite(r["ratio_vs_L0"])]
    xmax = max(finite) * 1.25
    for j, name in enumerate(CONTROLLERS):
        for i, lay in enumerate(layers):
            r = next(q for q in rows if q["layer"] == lay and q["controller"] == name)
            y = i + (j - 1) * h
            if math.isfinite(r["ratio_vs_L0"]):
                ax.barh(y, r["ratio_vs_L0"], h * 0.9, color=COLORS[name],
                        label=name if i == 0 else None)
                ax.annotate(f"×{r['ratio_vs_L0']:.2f}", (r["ratio_vs_L0"], y),
                            xytext=(4, 0), textcoords="offset points", va="center",
                            fontsize=8, color="#333333")
            else:
                ax.plot(0.06, y, marker="X", ms=9, color=COLORS[name], mec="white",
                        mew=1, ls="none", label=name if i == 0 else None)
                ax.annotate(f"unstable (diverged in {r['diverged']} seeds)", (0.06, y),
                            xytext=(9, 0), textcoords="offset points", va="center",
                            fontsize=8, color="#333333")
    ax.axvline(1.0, color="#999999", lw=1, ls="--")
    ax.set_yticks(range(len(layers)), [f"L0 + {l}" for l in layers], fontsize=9)
    ax.invert_yaxis()
    ax.set_xlabel("RMS LOS error / ideal (L0) error", color="#333333")
    ax.set_title("Imperfection ablation: each imperfection added to the ideal model on its own",
                 fontsize=11, color="#222222", loc="left")
    ax.legend(frameon=False, loc="upper right")
    ax.grid(axis="x", color="#eeeeee", lw=0.8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.set_xlim(0, xmax * 1.15)
    fig.tight_layout()
    fig.savefig(FIG / "e2_ablation.png", dpi=150)


if __name__ == "__main__":
    run()
