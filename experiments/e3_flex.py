"""E3 — Structural flexibility: from unstable to stable.

A) Stability map: if the actual mode frequency differs from the design assumption
   (150 Hz, e.g. an FEA estimate), which fix survives?
   Configuration: L0 + flexibility only (other imperfections off).
B) Cost: does the best fix (wide notch) hurt performance on the rigid model,
   and what does it gain with all imperfections on?

Run:      python experiments/e3_flex.py
Outputs:  results/tables/e3_stability_map.csv, results/tables/e3_summary.csv
          results/figures/e3_stability_map.png
"""
from __future__ import annotations

import csv
import math
from dataclasses import replace
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from loslab import AxisParams, LQRController, LQRWeights, sine
from loslab.realism import level, single_layer
from loslab.realistic import (DiscreteLQG, DiscreteLQR, DiscretePID, NotchFiltered,
                              rms_after, simulate_realistic)

ROOT = Path(__file__).resolve().parents[1]
TAB = ROOT / "results" / "tables"
FIG = ROOT / "results" / "figures"

F_NOMINAL = 150.0                     # mode frequency assumed in the design [Hz]
F_ACTUAL = [60, 90, 120, 135, 150, 165, 180, 225, 300, 400]
D = sine(0.02, 2.0)
N_SEEDS = 5

P = AxisParams()
K = LQRController.design(P).K
K_SLOW = LQRController.design(P, LQRWeights(R=np.array([[1.0]]))).K   # control effort weighted 10× more

VARIANTS = {
    "LQR (rigid model)": lambda c: DiscreteLQR(K),
    "LQR, lower bandwidth (R=1)": lambda c: DiscreteLQR(K_SLOW),
    "LQR + narrow notch (ζp=0.3)": lambda c: NotchFiltered(DiscreteLQR(K), F_NOMINAL, zeta_p=0.3),
    "LQR + notch (ζp=0.7)": lambda c: NotchFiltered(DiscreteLQR(K), F_NOMINAL, zeta_p=0.7),
    "LQR + wide notch (ζp=1.5)": lambda c: NotchFiltered(DiscreteLQR(K), F_NOMINAL, zeta_p=1.5),
}

FINAL = {
    "PID": lambda c: DiscretePID(K),
    "PID + wide notch": lambda c: NotchFiltered(DiscretePID(K), F_NOMINAL, zeta_p=1.5),
    "LQR": lambda c: DiscreteLQR(K),
    "LQR + wide notch": lambda c: NotchFiltered(DiscreteLQR(K), F_NOMINAL, zeta_p=1.5),
    "LQG": lambda c: DiscreteLQG(K, P, c),
    "LQG + wide notch": lambda c: NotchFiltered(DiscreteLQG(K, P, c), F_NOMINAL, zeta_p=1.5),
}


def rms_seeds(c, make, seeds):
    vals = [rms_after(simulate_realistic(P, c, make(c), D, seed=s)) for s in range(seeds)]
    return float(np.mean(vals)) if all(math.isfinite(v) for v in vals) else math.inf


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def stability_map():
    rows = []
    for name, make in VARIANTS.items():
        for f in F_ACTUAL:
            c = replace(single_layer("L5 Flexibility"), flex_freq=float(f))
            rows.append({"variant": name, "f_actual_Hz": f, "rms_deg": rms_seeds(c, make, 1)})
        print(name, " ".join("✕" if math.isinf(r["rms_deg"]) else "✓"
                             for r in rows if r["variant"] == name))
    write_csv(TAB / "e3_stability_map.csv", rows)
    return rows


def summary():
    configs = {
        "Rigid (L0)": level(0),
        "L0 + 150 Hz mode": single_layer("L5 Flexibility"),
        "All imperfections (L5)": level(5),
    }
    rows = []
    for name, make in FINAL.items():
        row = {"controller": name}
        for cname, c in configs.items():
            row[cname] = rms_seeds(c, make, N_SEEDS)
        rows.append(row)
        print(f"{name:<22}", "  ".join(
            f"{k}: {'UNSTABLE' if math.isinf(v) else f'{v:.4f}°'}"
            for k, v in row.items() if k != "controller"))
    write_csv(TAB / "e3_summary.csv", rows)
    return rows


def plot_map(rows):
    names = list(VARIANTS)
    fig, ax = plt.subplots(figsize=(11, 3.9))
    for i, name in enumerate(names):
        for j, f in enumerate(F_ACTUAL):
            v = next(r["rms_deg"] for r in rows if r["variant"] == name and r["f_actual_Hz"] == f)
            ok = math.isfinite(v)
            ax.add_patch(plt.Rectangle((j + 0.04, i + 0.06), 0.92, 0.88,
                                       color="#eeeeee" if ok else "#dc3c3d", lw=0))
            ax.text(j + 0.5, i + 0.5, f"{v:.3f}°" if ok else "✕ unstable", ha="center",
                    va="center", fontsize=8, color="#333333" if ok else "white")
    jn = F_ACTUAL.index(int(F_NOMINAL))
    ax.add_patch(plt.Rectangle((jn, 0), 1, len(names), fill=False, ec="#222222", lw=1.5))
    ax.text(jn + 0.5, -0.15, "design frequency", ha="center", va="bottom", fontsize=8,
            color="#222222")
    ax.set_xlim(0, len(F_ACTUAL))
    ax.set_ylim(len(names), -0.6)
    ax.set_xticks(np.arange(len(F_ACTUAL)) + 0.5, [f"{f}" for f in F_ACTUAL])
    ax.set_yticks(np.arange(len(names)) + 0.5, names)
    ax.set_xlabel("Actual structural mode frequency [Hz]  (notch tuned to 150 Hz)", color="#333333")
    ax.set_title("Stability map: LQR designed on the rigid model, and fixes\n"
                 "cell: RMS LOS error (L0 + flexibility, 2 Hz disturbance)",
                 fontsize=11, color="#222222", loc="left")
    ax.tick_params(length=0, colors="#444444")
    for s in ax.spines.values():
        s.set_visible(False)
    fig.tight_layout()
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "e3_stability_map.png", dpi=150)


if __name__ == "__main__":
    rows = stability_map()
    plot_map(rows)
    print()
    summary()
