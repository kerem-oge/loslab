"""E5 — Virtual IR camera: what stabilization does to the image.

With all imperfections on (L5), the LOS error of two controllers is fed into a virtual
narrow-FOV IR camera and a side-by-side video is produced:
    left:   LQR (rigid model, sensitive to bias)
    right:  LQG + wide notch (best fix from E3)

Run:      python experiments/e5_camera.py
Outputs:  results/videos/e5_camera.mp4 (if ffmpeg is available), results/videos/e5_camera.gif
             results/figures/e5_jitter_overlay.png, results/tables/e5_camera.csv
"""
from __future__ import annotations

import csv
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from loslab import AxisParams, LQRController, sine
from loslab.camera import CameraSpec, make_scene, render
from loslab.realism import level
from loslab.realistic import (DiscreteLQG, DiscreteLQR, NotchFiltered,
                              simulate_realistic)

ROOT = Path(__file__).resolve().parents[1]
VID = ROOT / "results" / "videos"
FIG = ROOT / "results" / "figures"
TAB = ROOT / "results" / "tables"

FPS = 30
T0, T1 = 1.0, 5.0                     # first 1 s is transient, skipped
SPEC = CameraSpec()
COLORS = {"LQR": (244, 114, 48), "LQG": (0, 184, 148)}   # same slots as in the figures
BG, INK, MUTED = (18, 18, 18), (235, 235, 235), (150, 150, 150)


def font(size):
    for name in ("DejaVuSans.ttf", "arial.ttf", "Arial.ttf", "segoeui.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def simulate():
    p = AxisParams()
    K = LQRController.design(p).K
    c = level(5)
    d = sine(0.02, 2.0)
    runs = {
        "LQR": ("LQR — rigid design", DiscreteLQR(K)),
        "LQG": ("LQG + wide notch", NotchFiltered(DiscreteLQG(K, p, c), 150.0, zeta_p=1.5)),
    }
    out = {}
    for key, (label, ctrl) in runs.items():
        r = simulate_realistic(p, c, ctrl, d, t_end=T1 + 0.05, seed=0)
        out[key] = (label, r)
    return out


def los_at(r, t):
    return np.interp(t, r.t, r.los_deg)


def frame_panels(scene, sims, k, rng):
    t = T0 + k / FPS
    ts = t - SPEC.exposure_s + np.linspace(0, SPEC.exposure_s, SPEC.exposure_samples)
    panels = {}
    for key, (_, r) in sims.items():
        img = render(scene, SPEC, los_at(r, ts), rng)
        panels[key] = Image.fromarray((img * 255).astype(np.uint8)).convert("RGB")
    return t, panels


def compose(t, panels, sims, traces, f_title, f_lbl, f_small):
    W, H = SPEC.width, SPEC.height
    gap, top, bottom = 12, 64, 150
    canvas = Image.new("RGB", (2 * W + gap, top + H + bottom), BG)
    dr = ImageDraw.Draw(canvas)
    dr.text((14, 10), "Virtual IR camera — all imperfections on (L5), 2 Hz disturbance",
            font=f_title, fill=INK)
    dr.text((14, 38), f"narrow FOV {SPEC.hfov_deg}°  ·  {SPEC.ifov_deg*1e3:.2f} m° / pixel  ·  "
                      f"exposure {SPEC.exposure_s*1e3:.0f} ms  ·  synthetic scene",
            font=f_small, fill=MUTED)

    for i, key in enumerate(("LQR", "LQG")):
        x0 = i * (W + gap)
        canvas.paste(panels[key], (x0, top))
        cx, cy = x0 + W // 2, top + H // 2
        for a, b in [((cx - 40, cy), (cx - 12, cy)), ((cx + 12, cy), (cx + 40, cy)),
                     ((cx, cy - 40), (cx, cy - 12)), ((cx, cy + 12), (cx, cy + 40))]:
            dr.line([a, b], fill=COLORS[key], width=2)
        label, r = sims[key]
        err_px = los_at(r, t) / SPEC.ifov_deg
        dr.rectangle([x0 + 10, top + 10, x0 + 24, top + 24], fill=COLORS[key])
        dr.text((x0 + 32, top + 7), label, font=f_lbl, fill=INK, stroke_width=2,
                stroke_fill=BG)
        dr.text((x0 + 32, top + 34), f"current shift {err_px:+6.1f} px", font=f_small,
                fill=INK, stroke_width=2, stroke_fill=BG)

    # bottom strip: pixel-shift trace
    y_mid = top + H + bottom // 2 + 6
    px_per_s = (2 * W + gap - 120) / (T1 - T0)
    scale = 1.1
    x_axis0 = 100
    dr.line([(x_axis0, y_mid), (2 * W + gap - 20, y_mid)], fill=(70, 70, 70), width=1)
    dr.text((14, top + H + 8), "Vertical image shift [pixels]", font=f_small, fill=MUTED)
    for v in (-40, 40):
        yy = y_mid - v * scale
        dr.line([(x_axis0, yy), (2 * W + gap - 20, yy)], fill=(45, 45, 45), width=1)
        dr.text((x_axis0 - 40, yy - 9), f"{v:+d}", font=f_small, fill=MUTED)
    dr.text((x_axis0 - 22, y_mid - 9), "0", font=f_small, fill=MUTED)
    for key in ("LQR", "LQG"):
        tt, ee = traces[key]
        m = tt <= t
        if m.sum() > 1:
            pts = [(x_axis0 + (a - T0) * px_per_s, y_mid - e * scale)
                   for a, e in zip(tt[m], ee[m])]
            dr.line(pts, fill=COLORS[key], width=2)
    xc = x_axis0 + (t - T0) * px_per_s
    dr.line([(xc, y_mid - 60), (xc, y_mid + 60)], fill=(120, 120, 120), width=1)
    dr.text((2 * W + gap - 90, top + H + 8), f"t = {t:4.2f} s", font=f_small, fill=MUTED)
    return canvas


def main():
    sims = simulate()
    scene = make_scene(SPEC)
    rng = np.random.default_rng(0)
    n = int((T1 - T0) * FPS)
    tt = np.linspace(T0, T1, 800)
    traces = {k: (tt, los_at(r, tt) / SPEC.ifov_deg) for k, (_, r) in sims.items()}

    rows = []
    for key, (label, r) in sims.items():
        i = r.t >= T0
        px = r.los_deg[i] / SPEC.ifov_deg
        rows.append({"controller": label, "rms_los_deg": float(np.sqrt(np.mean(r.los_deg[i] ** 2))),
                     "rms_shift_px": float(np.sqrt(np.mean(px**2))),
                     "peak_shift_px": float(np.max(np.abs(px)))})
        print(f"{label:<22} RMS {rows[-1]['rms_shift_px']:.1f} px, peak {rows[-1]['peak_shift_px']:.1f} px")
    TAB.mkdir(parents=True, exist_ok=True)
    with (TAB / "e5_camera.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)

    f_title, f_lbl, f_small = font(22), font(20), font(15)
    VID.mkdir(parents=True, exist_ok=True)
    frames = []
    with tempfile.TemporaryDirectory() as tmp:
        for k in range(n):
            t, panels = frame_panels(scene, sims, k, rng)
            im = compose(t, panels, sims, traces, f_title, f_lbl, f_small)
            im.save(Path(tmp) / f"f{k:04d}.png")
            if k % 2 == 0:                                   # GIF: 15 fps, half resolution
                frames.append(im.resize((im.width // 2, im.height // 2), Image.LANCZOS)
                              .convert("P", palette=Image.ADAPTIVE, colors=128))
        if shutil.which("ffmpeg"):
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS),
                            "-i", str(Path(tmp) / "f%04d.png"), "-c:v", "libx264",
                            "-preset", "veryfast", "-pix_fmt", "yuv420p", "-crf", "20",
                            str(VID / "e5_camera.mp4")], check=True)
            print("Video:", (VID / "e5_camera.mp4").relative_to(ROOT))
    frames[0].save(VID / "e5_camera.gif", save_all=True, append_images=frames[1:],
                   duration=1000 // 15, loop=0, optimize=True)
    print("GIF:", (VID / "e5_camera.gif").relative_to(ROOT))

    overlay(scene, sims)


def overlay(scene, sims):
    """All frames over 1 s overlaid: the footprint of the jitter."""
    rng = np.random.default_rng(1)
    W, H = SPEC.width, SPEC.height
    crop = (W // 2 - 160, H // 2 - 110, W // 2 + 160, H // 2 + 110)
    tiles = []
    for key in ("LQR", "LQG"):
        _, r = sims[key]
        ts = np.linspace(2.0, 3.0, 120)
        acc = np.mean([render(scene, SPEC, [los_at(r, t)], rng) for t in ts], axis=0)
        tile = Image.fromarray((acc * 255).astype(np.uint8)).crop(crop).resize((640, 440))
        tiles.append(tile.convert("RGB"))
    f_lbl, f_small = font(20), font(15)
    canvas = Image.new("RGB", (2 * 640 + 12, 440 + 70), BG)
    dr = ImageDraw.Draw(canvas)
    dr.text((14, 10), "1 second of frames overlaid (center, 2× zoom)",
            font=f_lbl, fill=INK)
    dr.text((14, 40), "Blur = line-of-sight jitter. Synthetic scene, simulation result.",
            font=f_small, fill=MUTED)
    for i, key in enumerate(("LQR", "LQG")):
        x0 = i * 652
        canvas.paste(tiles[i], (x0, 70))
        dr.rectangle([x0 + 10, 80, x0 + 24, 94], fill=COLORS[key])
        dr.text((x0 + 32, 77), sims[key][0], font=f_lbl, fill=INK, stroke_width=2,
                stroke_fill=BG)
    FIG.mkdir(parents=True, exist_ok=True)
    canvas.save(FIG / "e5_jitter_overlay.png")
    print("Figure:", (FIG / "e5_jitter_overlay.png").relative_to(ROOT))


if __name__ == "__main__":
    main()
