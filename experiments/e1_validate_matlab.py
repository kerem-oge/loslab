"""E1 — MATLAB–Python cross-validation.

Compares the Python simulator with the results of the earlier MATLAB/Simulink study
(matlab_ref/gimbal_LQR_frequency_results.csv).

Run:      python experiments/e1_validate_matlab.py
Outputs:    results/tables/e1_validation.csv, results/figures/e1_validation.png
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from loslab import AxisParams, LQRController, simulate, sine, summarize

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / "matlab_ref" / "gimbal_LQR_frequency_results.csv"
OUT_TABLE = ROOT / "results" / "tables" / "e1_validation.csv"
OUT_FIG = ROOT / "results" / "figures" / "e1_validation.png"

FREQS = [1.0, 2.0, 5.0]
METRICS = ["RMS_Error_deg", "Peak_Error_deg", "RMS_Torque_Nm", "Peak_Torque_Nm"]


def load_reference() -> dict[float, dict[str, float]]:
    with REF.open(encoding="utf-8") as fh:
        return {float(r["Frequency_Hz"]): {m: float(r[m]) for m in METRICS}
                for r in csv.DictReader(fh)}


def run() -> list[dict]:
    p = AxisParams()
    ctrl = LQRController.design(p)
    ref = load_reference()
    print(f"LQR K = {ctrl.K.ravel()}  (MATLAB: [31.6228, 3.3463])")

    rows, sims = [], {}
    for f in FREQS:
        r = simulate(p, ctrl, sine(0.02, f), t_end=10.0, dt=1e-4)
        sims[f] = r
        py = summarize(r, t_from=1.0)
        for m in METRICS:
            rel = (py[m] - ref[f][m]) / ref[f][m] * 100
            rows.append({"Frequency_Hz": f, "Metric": m, "MATLAB": ref[f][m],
                         "Python": round(py[m], 6), "Diff_pct": round(rel, 2)})

    OUT_TABLE.parent.mkdir(parents=True, exist_ok=True)
    with OUT_TABLE.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    for row in rows:
        print(f"{row['Frequency_Hz']:>4.0f} Hz  {row['Metric']:<15} "
              f"MATLAB {row['MATLAB']:.6f}  Python {row['Python']:.6f}  "
              f"diff {row['Diff_pct']:+.2f} %")

    plot(sims, rows)
    return rows


def plot(sims, rows) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4))
    for f, r in sims.items():
        i = r.t >= 1.0
        ax1.plot(r.t[i], r.theta_deg[i], lw=1, label=f"{f:.0f} Hz")
    ax1.set(xlabel="Time [s]", ylabel="LOS error [°]",
            title="Python simulation — LQR, sine disturbance")
    ax1.grid(alpha=0.3)
    ax1.legend()

    rms = [r for r in rows if r["Metric"] == "RMS_Error_deg"]
    x = np.arange(len(rms))
    ax2.bar(x - 0.2, [r["MATLAB"] for r in rms], 0.4, label="MATLAB/Simulink")
    ax2.bar(x + 0.2, [r["Python"] for r in rms], 0.4, label="Python (LOSLab)")
    for xi, r in zip(x, rms):
        ax2.annotate(f"{r['Diff_pct']:+.1f}%", (xi + 0.2, r["Python"]),
                     ha="center", va="bottom", fontsize=8)
    ax2.set_xticks(x, [f"{r['Frequency_Hz']:.0f} Hz" for r in rms])
    ax2.set(ylabel="RMS LOS error [°]", title="E1 — MATLAB vs. Python")
    ax2.grid(alpha=0.3, axis="y")
    ax2.legend()

    fig.tight_layout()
    OUT_FIG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_FIG, dpi=150)
    print(f"Figure: {OUT_FIG.relative_to(ROOT)}")


if __name__ == "__main__":
    run()
