#!/usr/bin/env python3
"""Video of the real Furuta pendulum with the measured curves drawn in sync, one clip per filmed run.

    python experiments/make_video.py [--video 2] [--before 1.5] [--after 8] [--out video/furuta_sync_v2.mp4]

The phone videos are in video/ (not versioned). Sync: in every filmed swing-up, the frame where the pendulum passes
horizontal on the way up (picked by eye on a frame-by-frame sheet) is matched with the instant the measured theta2
crosses 90 deg (linear interpolation of the 50 Hz data). That places the run's t = 0 in the video to about one
frame (33 ms); the offsets between runs agree with the command times in the bridge log to within a second.
Output: H.264, 1920x1080, the phone's frame rate, no audio (add the music in the editor).
"""
import argparse, os, subprocess, sys

import cv2
import imageio_ffmpeg
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.io import loadmat

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DATA = os.path.join(HERE, "data", "final")

# (video file, run file, frame where the pendulum passes horizontal on the way up)
SYNC = {
    1: ("primeiro_video.mp4", [("r04_esp32_113458.mat", 997), ("r04_chronos_pc6_113532.mat", 2013)]),
    2: ("segundo_video.mp4", [("r08_acados_pc_114338.mat", 281), ("r08_esp32_114411.mat", 1272),
                              ("r08_chronos_pc6_114445.mat", 2317)]),
    # disturbance test (04/12, 12:59, not part of the campaign): manual taps on the balanced pendulum, 30 s run
    3: ("perturbacao.mp4", [("../disturbance/r01_esp32_125901.mat", 107)]),
}
ARM = {   # label, colour: the same as the paper's figures (make_experiment_figures.m)
    "esp32": ("CHRONOS embedded on the ESP32-S3", "qLPV-MPC, N = 6, computed on the board", "#7b5cd6"),
    "chronos_pc6": ("CHRONOS on the PC", "qLPV-MPC, N = 6, PC in the loop over USB", "#7b5cd6"),
    "chronos_pc": ("CHRONOS on the PC", "qLPV-MPC, N = 40, PC in the loop over USB", "#257de0"),
    "acados_pc": ("acados on the PC", "NMPC (SQP-RTI), N = 40, PC in the loop over USB", "#f47230"),
}
# horizontal crop of each video (fractions of the width): video 2 drops the right 12% (speaker, power strip); the
# full height is kept (the upright pendulum reaches the top, the hanging one the bottom) and the narrower image is
# centred in its panel
CROP = {1: (0.0, 1.0), 2: (0.0, 0.88), 3: (0.0, 1.0)}
W, H = 1920, 1080


def place(img, fr, x, y, w, h, crop):
    """Crop fr horizontally, scale it to fit w x h keeping the aspect, centre it in that box of img."""
    fw = fr.shape[1]
    fr = fr[:, int(crop[0] * fw):int(crop[1] * fw)]
    sc = min(w / fr.shape[1], h / fr.shape[0])
    nw, nh = int(round(fr.shape[1] * sc)), int(round(fr.shape[0] * sc))
    ox, oy = x + (w - nw) // 2, y + (h - nh) // 2
    img[oy:oy + nh, ox:ox + nw] = cv2.resize(fr, (nw, nh), interpolation=cv2.INTER_AREA)
BG, FG, GRID, MUTED = "#101418", "#e8eaed", "#2a3038", "#9aa0a6"


def load_run(name):
    m = loadmat(os.path.join(DATA, name), squeeze_me=True)
    t = np.asarray(m["t"], float) - float(m["t"][0])
    th2 = np.asarray(m["theta2_ctl"], float)
    th2 = th2 - 2 * np.pi * np.round(th2[-1] / (2 * np.pi))   # upright (at the end) = 0
    w = np.abs(np.angle(np.exp(1j * th2)))
    up = w < np.radians(20)
    cap = next((t[i] for i in range(len(t)) if up[i:i + 25].all() and len(up[i:]) >= 25), np.nan)
    i = int(np.argmax(w < np.pi / 2))
    cross = t[i - 1] + (w[i - 1] - np.pi / 2) / (w[i - 1] - w[i]) * (t[i] - t[i - 1])
    return dict(t=t, th1=np.degrees(np.asarray(m["theta1"], float)), th2=np.degrees(th2),
                u=np.asarray(m["u"], float), tc=np.asarray(m["t_calc_ms"], float), cross=cross, capture=cap,
                arm=os.path.basename(name).split("_", 1)[1].rsplit("_", 1)[0], rnd=int(os.path.basename(name)[1:3]))


class Panel:
    """The curves on the right: theta2, theta1, u and t_c, drawn up to the current time."""

    def __init__(self, run, width, height, t0, t1):
        self.r, self.t0, self.t1 = run, t0, t1
        dpi = 100
        self.fig = plt.figure(figsize=(width / dpi, height / dpi), dpi=dpi, facecolor=BG)
        gs = self.fig.add_gridspec(4, 1, left=0.15, right=0.96, top=0.97, bottom=0.07, hspace=0.38)
        col = ARM[run["arm"]][2]
        spec = [("th2", r"pendulum $\theta_2$ [deg]"), ("th1", r"arm $\theta_1$ [deg]"), ("u", r"control input $u$ [N m]"),
                ("tc", r"solve time $t_c$ [ms]")]
        self.lines, self.dots = [], []
        for k, (key, lab) in enumerate(spec):
            ax = self.fig.add_subplot(gs[k])
            ax.set_facecolor(BG)
            for s in ax.spines.values():
                s.set_color(GRID)
            ax.tick_params(colors=MUTED, labelsize=11)
            ax.grid(True, color=GRID, lw=0.8)
            ax.set_xlim(t0, t1)
            y = run[key][(run["t"] >= t0) & (run["t"] <= t1)]
            y = y[np.isfinite(y)]
            lo, hi = (y.min(), y.max()) if y.size else (0, 1)
            pad = 0.08 * (hi - lo + 1e-9)
            if key == "th2":
                lo, hi = min(lo, -200), max(hi, 200)
                ax.set_yticks(np.arange(-720, 721, 180))
                ax.axhline(0, color=MUTED, lw=0.8, ls=":")
            if key == "tc":
                lo, hi = 0, max(hi, 22)
                ax.axhline(20, color=MUTED, lw=0.8, ls=":")
                ax.text(t1, 20, "sampling period 20 ms ", color=MUTED, fontsize=10, ha="right", va="bottom")
            ax.set_ylim(lo - pad, hi + pad)
            ax.set_ylabel(lab, color=FG, fontsize=12)
            if k == 3:
                ax.set_xlabel("time since the start of the swing-up [s]", color=FG, fontsize=12)
            ln, = ax.plot([], [], color=col, lw=2.2 if key != "tc" else 1.4, drawstyle="steps-post" if key in
                          ("u", "tc") else "default")
            dot, = ax.plot([], [], "o", color=col, ms=6)
            self.lines.append((key, ln))
            self.dots.append(dot)
            if not np.isnan(run["capture"]):
                ax.axvline(run["capture"], color=MUTED, lw=0.8, ls="--", alpha=0)   # shown once reached
        self.cap_lines = [ax.lines[-1] for ax in self.fig.axes] if not np.isnan(run["capture"]) else []
        self.canvas = self.fig.canvas

    def render(self, now):
        r = self.r
        sel = (r["t"] <= now) & (r["t"] >= self.t0)
        for (key, ln), dot in zip(self.lines, self.dots):
            ln.set_data(r["t"][sel], r[key][sel])
            dot.set_data(r["t"][sel][-1:], r[key][sel][-1:]) if sel.any() else dot.set_data([], [])
        for cl in self.cap_lines:
            cl.set_alpha(0.9 if now >= r["capture"] else 0)
        self.canvas.draw()
        img = np.asarray(self.canvas.buffer_rgba())[..., :3]
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)


def put(img, text, xy, size, color=FG, bold=False):
    c = tuple(int(color.lstrip("#")[i:i + 2], 16) for i in (4, 2, 0))
    cv2.putText(img, text, xy, cv2.FONT_HERSHEY_DUPLEX if bold else cv2.FONT_HERSHEY_SIMPLEX, size, c,
                2 if bold else 1, cv2.LINE_AA)


def badge(img, text, x, y):
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
    sub = img[y:y + th + 16, x:x + tw + 20]
    sub[:] = (sub * 0.4).astype(np.uint8)
    put(img, text, (x + 10, y + th + 8), 0.6)


HW = {"esp32": "on a 240 MHz microcontroller (ESP32-S3)", "chronos_pc6": "on a laptop (x86)",
      "chronos_pc": "on a laptop (x86)", "acados_pc": "on a laptop (x86)"}


class ComparePanel:
    """Bottom strip of the comparison: theta2, u and t_c of both runs, overlaid, drawn up to the current time."""

    def __init__(self, runs, width, height, t0, t1):
        self.runs, self.t0 = runs, t0
        dpi = 100
        self.fig = plt.figure(figsize=(width / dpi, height / dpi), dpi=dpi, facecolor=BG)
        gs = self.fig.add_gridspec(1, 3, left=0.05, right=0.985, top=0.9, bottom=0.17, wspace=0.22)
        spec = [("th2", r"pendulum $\theta_2$ [deg]"), ("u", r"control input $u$ [N m]"), ("tc", r"solve time $t_c$ [ms]")]
        self.lines = []
        for k, (key, lab) in enumerate(spec):
            ax = self.fig.add_subplot(gs[k])
            ax.set_facecolor(BG)
            for sp in ax.spines.values():
                sp.set_color(GRID)
            ax.tick_params(colors=MUTED, labelsize=11)
            ax.grid(True, color=GRID, lw=0.8)
            ax.set_xlim(t0, t1)
            ax.set_title(lab, color=FG, fontsize=13, loc="left")
            ax.set_xlabel("time since the start of the swing-up [s]", color=MUTED, fontsize=11)
            ys = np.concatenate([r[key][(r["t"] >= t0) & (r["t"] <= t1)] for r in runs])
            ys = ys[np.isfinite(ys)]
            if key == "th2":
                ax.set_yticks(np.arange(-720, 721, 180))
                ax.set_ylim(min(ys.min(), -200) - 20, max(ys.max(), 200) + 20)
                ax.axhline(0, color=MUTED, lw=0.8, ls=":")
            elif key == "u":
                ax.set_ylim(-2.7, 2.7)
            else:
                ax.set_yscale("log")
                ax.set_ylim(0.1, 40)
                ax.set_yticks([0.1, 1, 10])
                ax.set_yticklabels(["0.1", "1", "10"])
                ax.axhline(20, color=MUTED, lw=0.8, ls=":")
                ax.text(t1, 20, "sampling period 20 ms ", color=MUTED, fontsize=10, ha="right", va="bottom")
            for r in runs:
                col = ARM[r["arm"]][2]
                ln, = ax.plot([], [], color=col, lw=2.0 if key == "th2" else 1.4,
                              drawstyle="steps-post" if key != "th2" else "default")
                dot, = ax.plot([], [], "o", color=col, ms=5)
                self.lines.append((r, key, ln, dot))
        self.canvas = self.fig.canvas

    def render(self, now):
        for r, key, ln, dot in self.lines:
            sel = (r["t"] <= now) & (r["t"] >= self.t0)
            ln.set_data(r["t"][sel], r[key][sel])
            dot.set_data(r["t"][sel][-1:], r[key][sel][-1:])
        self.canvas.draw()
        return cv2.cvtColor(np.asarray(self.canvas.buffer_rgba())[..., :3], cv2.COLOR_RGB2BGR)


def compare(writer, fps, video, names, before, after):
    """Two filmed runs side by side (top) and their curves overlaid (bottom), aligned at the start of the swing-up."""
    vname, runs = SYNC[video]
    cross = dict(runs)
    cap = cv2.VideoCapture(os.path.join(ROOT, "video", vname))
    R = [load_run(n) for n in names]
    f0 = [cross[n] / fps - r["cross"] for n, r in zip(names, R)]
    vh = 540
    vw = int(round(vh * 16 / 9))   # 960 x 540 each
    panel = ComparePanel(R, W, H - vh, -before, after)
    n_frames = int(round((before + after) * fps))
    for j in range(n_frames):
        now = -before + j / fps
        img = np.full((H, W, 3), (24, 20, 16), np.uint8)
        for k, (r, t0) in enumerate(zip(R, f0)):
            cap.set(cv2.CAP_PROP_POS_FRAMES, int(round((t0 + now) * fps)))
            ok, fr = cap.read()
            x = k * vw
            place(img, fr, x, 0, vw, vh, CROP[video])
            lab, sub, col = ARM[r["arm"]]
            img[vh - 92:vh, x:x + vw] = (img[vh - 92:vh, x:x + vw] * 0.35).astype(np.uint8)
            cv2.rectangle(img, (x + 20, vh - 80), (x + 30, vh - 56), tuple(int(col[i:i + 2], 16) for i in (5, 3, 1)), -1)
            put(img, lab, (x + 42, vh - 58), 0.85, bold=True)
            put(img, f"{sub.split(',')[0]}, computed {HW[r['arm']]}", (x + 42, vh - 30), 0.55, MUTED)
            st = "balanced at %.2f s" % r["capture"] if not np.isnan(r["capture"]) and now >= r["capture"] else ""
            put(img, st, (x + vw - 260, vh - 58), 0.7)
        cv2.line(img, (vw, 0), (vw, vh), (60, 50, 42), 2)
        badge(img, "REAL TIME", 20, 20)
        put(img, f"t = {now:+.2f} s", (W // 2 - 70, 45), 0.9)
        img[vh:] = panel.render(now)
        writer.send(np.ascontiguousarray(img[..., ::-1]))
    plt.close(panel.fig)
    print(f"comparison {names}: {n_frames} frames", flush=True)
    return n_frames


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--video", type=int, default=2, choices=sorted(SYNC))
    ap.add_argument("--before", type=float, default=1.5, help="seconds before the start of the swing-up")
    ap.add_argument("--after", type=float, default=8.0, help="seconds after the start of the swing-up")
    ap.add_argument("--out", default=None)
    ap.add_argument("--title", default=None, help="caption title of the clips (default: the configuration)")
    ap.add_argument("--compare", nargs="+", default=["r08_esp32_114411.mat", "r08_acados_pc_114338.mat"],
                    help="two runs of the same video for the final side-by-side comparison ('none': skip)")
    a = ap.parse_args()
    vname, runs = SYNC[a.video]
    out = a.out or os.path.join(ROOT, "video", f"furuta_sync_v{a.video}.mp4")
    cap = cv2.VideoCapture(os.path.join(ROOT, "video", vname))
    fps = cap.get(cv2.CAP_PROP_FPS)
    ok, fr = cap.read()
    portrait = fr.shape[0] > fr.shape[1]
    # layout: video left (scaled to the full height if portrait, to 1240 wide if landscape), curves right
    vw, vh = (int(round(H * fr.shape[1] / fr.shape[0])), H) if portrait else (1240, int(round(1240 * 9 / 16)))
    vx, vy = 0, 0 if portrait else (H - vh) // 2 - 60
    pw = W - vw
    writer = imageio_ffmpeg.write_frames(out, (W, H), fps=fps, codec="libx264", quality=None,
                                         output_params=["-crf", "18", "-preset", "medium", "-pix_fmt", "yuv420p"],
                                         macro_block_size=1)
    writer.send(None)
    n = 0
    for name, frame_cross in runs:
        r = load_run(name)
        f0 = frame_cross / fps - r["cross"]                      # video time of the run's t = 0
        lab, sub, col = ARM[r["arm"]]
        if a.title:
            lab, sub = a.title, f"{lab}, {sub.split(', ', 1)[1]}"
        panel = Panel(r, pw, H, -a.before, a.after)
        i0, i1 = int(round((f0 - a.before) * fps)), int(round((f0 + a.after) * fps))
        cap.set(cv2.CAP_PROP_POS_FRAMES, i0)
        for i in range(i0, i1):
            ok, fr = cap.read()
            if not ok:
                break
            now = i / fps - f0
            img = np.full((H, W, 3), (24, 20, 16), np.uint8)
            place(img, fr, vx, vy, vw, vh, CROP[a.video])
            img[:, vw:] = panel.render(now)
            # caption: on the video (portrait) or under it (landscape)
            cy = vy + vh + 55 if not portrait else H - 150
            if portrait:
                img[cy - 45:H, :vw] = (img[cy - 45:H, :vw] * 0.35).astype(np.uint8)
            cv2.rectangle(img, (vx + 30, cy - 30), (vx + 42, cy - 2), tuple(int(col[k:k + 2], 16) for k in (5, 3, 1)),
                          -1)
            put(img, lab, (vx + 55, cy), 1.05 if not portrait else 0.8, bold=True)
            put(img, sub, (vx + 55, cy + 38), 0.75 if not portrait else 0.6, MUTED)
            st = f"t = {now:+.2f} s"
            if not np.isnan(r["capture"]) and now >= r["capture"]:
                st += f"    balanced at {r['capture']:.2f} s"
            put(img, st, (vx + 55, cy + 78), 0.8 if not portrait else 0.65)
            badge(img, "REAL TIME", vx + 20, (vy if not portrait else 0) + 20)
            writer.send(np.ascontiguousarray(img[..., ::-1]))
            n += 1
        plt.close(panel.fig)
        print(f"{name}: run t=0 at video {f0:.3f} s, {i1 - i0} frames", flush=True)
    if a.compare[0] != "none":
        n += compare(writer, fps, a.video, a.compare, a.before, a.after)
    writer.close()
    print(f"{out}: {n} frames, {n / fps:.1f} s")


if __name__ == "__main__":
    sys.exit(main())
