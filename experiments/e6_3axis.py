"""E6 — 3-axis gimbal: coupling, MIMO LQR and LQG.

1) Ladder (L0–L3) × 4 controllers × 3 seeds.
   Disturbance: roll 3 Hz, pitch 2 Hz, yaw 1 Hz; 0.02 N·m on each axis.
   L4 (friction/cable) and L5 (flexibility) are not in the 3-axis model yet.
2) Coupling sweep: off-diagonal inertia scaled by 0–3.8×;
   decentralized (per-axis) LQR compared with full MIMO LQR.
3) Virtual IR camera video: yaw -> horizontal, pitch -> vertical, roll -> rotation.

Run:  python experiments/e6_3axis.py   (~3–4 min)
"""
from __future__ import annotations

import sys
import csv
import math
import shutil
import subprocess
import tempfile
from dataclasses import replace
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw

from loslab.camera import CameraSpec, make_scene, render2d
from loslab.gimbal3d import (LQG3, PID3, Gimbal3Params, StateFeedback3, lqr_decentralized,
                             lqr_mimo, sine3, simulate3)
from loslab.realism import LEVEL_NAMES, level

ROOT = Path(__file__).resolve().parents[1]
TAB, FIG, VID = (ROOT / "results" / d for d in ("tables", "figures", "videos"))
for d in (TAB, FIG, VID):
    d.mkdir(parents=True, exist_ok=True)

N_LEVELS, N_SEEDS, T_END = 4, 3, 4.0
P = Gimbal3Params()
D = sine3()
NAMES = ["PID (per axis)", "LQR (decentralized)", "LQR (MIMO)", "LQG (MIMO)"]
COLORS = {"PID (per axis)": "#257de0", "LQR (decentralized)": "#f47230",
          "LQR (MIMO)": "#f2a600", "LQG (MIMO)": "#00b894"}   # slot 1, 2, 4, 3
MARKERS = {"PID (per axis)": "o", "LQR (decentralized)": "s", "LQR (MIMO)": "D",
           "LQG (MIMO)": "^"}


def controllers(p, c):
    Kd, Km = lqr_decentralized(p), lqr_mimo(p)
    return {"PID (per axis)": PID3(Kd), "LQR (decentralized)": StateFeedback3(Kd, "LQR (decentralized)"),
            "LQR (MIMO)": StateFeedback3(Km, "LQR (MIMO)"), "LQG (MIMO)": LQG3(Km, p, c)}


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def ladder():
    rows = []
    for n in range(N_LEVELS):
        c = level(n)
        for name in NAMES:
            los, roll = [], []
            for s in range(N_SEEDS):
                r = simulate3(P, c, controllers(P, c)[name], D, t_end=T_END, seed=s)
                los.append(r.los_rms())
                roll.append(r.roll_rms())
            rows.append({"level": LEVEL_NAMES[n], "controller": name,
                         "los_rms_deg": float(np.mean(los)), "los_std": float(np.std(los)),
                         "roll_rms_deg": float(np.mean(roll))})
            print(f"{LEVEL_NAMES[n]:<22} {name:<20} LOS {rows[-1]['los_rms_deg']:.4f}°  "
                  f"roll {rows[-1]['roll_rms_deg']:.4f}°")
    write_csv(TAB / "e6_ladder.csv", rows)
    return rows


def coupling_sweep():
    Dg = np.diag(np.diag(P.J))
    off = P.J - Dg
    rows = []
    for s in (0.0, 1.0, 2.0, 3.0, 3.8):
        p = replace(P, J=Dg + s * off)
        c = level(0)
        res = {}
        for name, K in (("LQR (decentralized)", lqr_decentralized(p)), ("LQR (MIMO)", lqr_mimo(p))):
            res[name] = simulate3(p, c, StateFeedback3(K, name), D, t_end=T_END).los_rms()
        coup = np.max(np.abs(off * s) / np.sqrt(np.outer(np.diag(Dg), np.diag(Dg))))
        rows.append({"offdiag_scale": s, "max_coupling_ratio": round(float(coup), 3), **res})
        print(f"coupling ×{s:<4} (largest J_ij/√(J_ii·J_jj) = {coup:.2f})  "
              f"decentralized {res['LQR (decentralized)']:.4f}°  MIMO {res['LQR (MIMO)']:.4f}°")
    write_csv(TAB / "e6_coupling.csv", rows)
    return rows


def plot_ladder(rows):
    fig, ax = plt.subplots(figsize=(10, 5))
    x = np.arange(N_LEVELS)
    for name in NAMES:
        r = [q for q in rows if q["controller"] == name]
        m = np.array([q["los_rms_deg"] for q in r])
        s = np.array([q["los_std"] for q in r])
        ax.errorbar(x, m, yerr=s, color=COLORS[name], marker=MARKERS[name], ms=8, lw=2,
                    capsize=3, label=name, mec="white", mew=1.5,
                    ls="--" if name == "LQR (MIMO)" else "-")
        if name != "LQR (decentralized)":
            lbl = "LQR (decentralized ≈ MIMO)" if name == "LQR (MIMO)" else name
            ax.annotate(lbl, (x[-1], m[-1]), xytext=(10, 0), textcoords="offset points",
                        va="center", fontsize=9, color="#333333")
    ax.set_xticks(x, [n.replace(" ", "\n", 1) for n in LEVEL_NAMES[:N_LEVELS]], fontsize=9)
    ax.set_ylabel("RMS LOS error, pitch+yaw [°]", color="#333333")
    ax.set_ylim(bottom=0)
    ax.set_xlim(-0.2, N_LEVELS - 1 + 0.9)
    ax.set_title("3 axes: realism ladder (L0–L3)\n"
                 f"MIMO and decentralized LQR overlap; the gap is on the estimation side ({N_SEEDS} seeds)",
                 fontsize=11, color="#222222", loc="left")
    ax.legend(frameon=False, loc="upper left")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    ax.grid(axis="y", color="#eeeeee")
    ax.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(FIG / "e6_3axis_ladder.png", dpi=150)


def video():
    """3-axis virtual camera video at L3 for LQR (decentralized) and LQG (MIMO)."""
    sys.path.insert(0, str(ROOT))                       # so 'experiments' imports when run as a script
    from experiments.e5_camera import BG, INK, MUTED, font
    spec = CameraSpec()
    mx = 260
    scene = make_scene(spec, margin_x=mx)
    c = level(3)
    sims = {}
    for key, name in (("LQR", "LQR (decentralized)"), ("LQG", "LQG (MIMO)")):
        sims[key] = (name, simulate3(P, c, controllers(P, c)[name], D, t_end=5.05, seed=0))
    col = {"LQR": (244, 114, 48), "LQG": (0, 184, 148)}
    fps, t0, t1 = 30, 1.0, 5.0
    f_title, f_lbl, f_small = font(22), font(20), font(15)
    rng = np.random.default_rng(0)
    W, H = spec.width, spec.height
    frames = []

    def ang(r, ts):
        return np.stack([np.interp(ts, r.t, r.angles_deg[:, i]) for i in range(3)], axis=1)

    with tempfile.TemporaryDirectory() as tmp:
        for k in range(int((t1 - t0) * fps)):
            t = t0 + k / fps
            ts = t - spec.exposure_s + np.linspace(0, spec.exposure_s, spec.exposure_samples)
            canvas = Image.new("RGB", (2 * W + 12, 64 + H + 16), BG)
            dr = ImageDraw.Draw(canvas)
            dr.text((14, 10), "Virtual IR camera — 3 axes, L3 (IMU errors + 500 Hz + delay)",
                    font=f_title, fill=INK)
            dr.text((14, 38), f"yaw → horizontal · pitch → vertical · roll → rotation  ·  narrow FOV "
                              f"{spec.hfov_deg}°  ·  synthetic scene", font=f_small, fill=MUTED)
            for i, key in enumerate(("LQR", "LQG")):
                name, r = sims[key]
                img = render2d(scene, spec, ang(r, ts), rng, margin_x=mx)
                x0 = i * (W + 12)
                canvas.paste(Image.fromarray((img * 255).astype(np.uint8)).convert("RGB"), (x0, 64))
                cx, cy = x0 + W // 2, 64 + H // 2
                for a, b in [((cx - 40, cy), (cx - 12, cy)), ((cx + 12, cy), (cx + 40, cy)),
                             ((cx, cy - 40), (cx, cy - 12)), ((cx, cy + 12), (cx, cy + 40))]:
                    dr.line([a, b], fill=col[key], width=2)
                a_now = ang(r, np.array([t]))[0]
                los_px = math.hypot(a_now[1], a_now[2]) / spec.ifov_deg
                dr.rectangle([x0 + 10, 74, x0 + 24, 88], fill=col[key])
                dr.text((x0 + 32, 71), name, font=f_lbl, fill=INK, stroke_width=2, stroke_fill=BG)
                dr.text((x0 + 32, 98), f"LOS shift {los_px:5.1f} px · roll {a_now[0]:+.3f}°",
                        font=f_small, fill=INK, stroke_width=2, stroke_fill=BG)
            canvas.save(Path(tmp) / f"f{k:04d}.png")
            if k % 2 == 0:
                frames.append(canvas.resize((canvas.width // 2, canvas.height // 2), Image.LANCZOS)
                              .convert("P", palette=Image.ADAPTIVE, colors=128))
        if shutil.which("ffmpeg"):
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps),
                            "-i", str(Path(tmp) / "f%04d.png"), "-c:v", "libx264", "-preset",
                            "veryfast", "-pix_fmt", "yuv420p", "-crf", "20",
                            str(VID / "e6_camera_3axis.mp4")], check=True)
    frames[0].save(VID / "e6_camera_3axis.gif", save_all=True, append_images=frames[1:],
                   duration=1000 // 15, loop=0, optimize=True)
    for key, (name, r) in sims.items():
        i = r.t >= t0
        e = r.angles_deg[i, 1:]
        print(f"video {name:<14} RMS LOS {np.sqrt(np.mean(np.sum(e**2, 1)))/spec.ifov_deg:.1f} px")


if __name__ == "__main__":
    import sys
    if "--plot-only" in sys.argv:
        with (TAB / "e6_ladder.csv").open(encoding="utf-8") as fh:
            rows = [{k: (float(v) if k.endswith(("deg", "std")) else v) for k, v in r.items()}
                    for r in csv.DictReader(fh)]
        plot_ladder(rows)
        raise SystemExit
    rows = ladder()
    plot_ladder(rows)
    print()
    coupling_sweep()
    print()
    video()
