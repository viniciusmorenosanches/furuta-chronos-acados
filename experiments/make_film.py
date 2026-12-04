"""Assemble the final video: title card, the platform (paper Figs. 2 and 3), the synchronised experiment video,
a divider, the disturbance-rejection clip and a closing card. Existing videos are only read.

    python experiments/make_film.py [--out video/furuta_film.mp4]
"""
import argparse, os

import cv2
import fitz  # PyMuPDF, to rasterise the wiring figure
import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
VID = os.path.join(ROOT, "video")
IMG = os.path.join(ROOT, "paper", "LPVS27_Furuta_CHRONOS", "img")
W, H = 1920, 1080
BG, FG, MUTED, ACCENT = (16, 20, 24), (232, 234, 237), (154, 160, 166), (123, 92, 214)   # RGB, as make_video.py
FONTS = "C:/Windows/Fonts/"

TITLE = ["Real-time Nonlinear MPC with CHRONOS:", "A Low-cost Furuta Pendulum Experimental Benchmark"]
AUTHORS = [("Alison de Oliveira Tristão", "1"), ("Vinícius M. Sanches", "1"), ("Bruno Oreques Fonseca", "1"),
           ("Ariel Medero Borrell", "2"), ("Marcelo M. Morato", "1,3")]
AFFIL = ["1  Dept. of Automation and Systems Engineering (EAS), Federal University of Santa Catarina (UFSC), Brazil",
         "2  Advanced Control Systems (SAC), Universitat Politècnica de Catalunya (UPC), Spain",
         "3  Univ. Grenoble Alpes, CNRS, Grenoble INP, GIPSA-lab, France"]


def font(name, size):
    return ImageFont.truetype(FONTS + name, size)


def canvas():
    im = Image.new("RGB", (W, H), BG)
    return im, ImageDraw.Draw(im)


def centred(d, y, text, f, fill):
    d.text(((W - d.textlength(text, font=f)) / 2, y), text, font=f, fill=fill)


def authors_line(d, y, size):
    """Authors with superscript affiliations, centred."""
    f, fs = font("segoeui.ttf", size), font("segoeui.ttf", int(size * 0.6))
    parts = []
    for i, (name, sup) in enumerate(AUTHORS):
        parts.append((name, f, 0))
        parts.append((sup, fs, -int(size * 0.15)))
        if i < len(AUTHORS) - 1:
            parts.append(("   ", f, 0))
    x = (W - sum(d.textlength(t, font=ff) for t, ff, _ in parts)) / 2
    for t, ff, dy in parts:
        d.text((x, y + dy), t, font=ff, fill=FG if ff is f else MUTED)
        x += d.textlength(t, font=ff)


def title_card(closing=False):
    im, d = canvas()
    ft = font("seguisb.ttf", 60)
    y0 = 300 if not closing else 260
    label = "Experimental video" if not closing else "Thank you for watching"
    centred(d, y0 - 90, label.upper(), font("seguisb.ttf", 24), ACCENT)
    for k, line in enumerate(TITLE):
        centred(d, y0 + k * 82, line, ft, FG)
    d.rectangle([(W - 120) // 2, y0 + 200, (W + 120) // 2, y0 + 205], fill=ACCENT)
    authors_line(d, y0 + 250, 34)
    for k, a in enumerate(AFFIL):
        centred(d, y0 + 330 + k * 36, a, font("segoeui.ttf", 22), MUTED)
    if closing:
        centred(d, y0 + 500, "qLPV-MPC with CHRONOS, embedded on an ESP32-S3, versus NMPC with acados on a laptop",
                font("segoeuii.ttf", 24), MUTED)
    return np.asarray(im)


def figure_card(fig, heading, sub, items, footer=None):
    """Figure on a white rounded card at the left, text at the right."""
    im, d = canvas()
    ch = 900
    cw = int(round(ch * fig.width / fig.height)) if fig.width / fig.height < 1.25 else 1100
    cw = min(cw, 1100)
    cx, cy = 90, (H - ch) // 2
    d.rounded_rectangle([cx, cy, cx + cw, cy + ch], 24, fill=(255, 255, 255))
    pad = 30
    sc = min((cw - 2 * pad) / fig.width, (ch - 2 * pad) / fig.height)
    f2 = fig.convert("RGB").resize((int(fig.width * sc), int(fig.height * sc)), Image.LANCZOS)
    im.paste(f2, (cx + (cw - f2.width) // 2, cy + (ch - f2.height) // 2))
    tx, tw = cx + cw + 80, W - (cx + cw + 80) - 90
    y = cy + 40
    d.text((tx, y), sub.upper(), font=font("seguisb.ttf", 22), fill=ACCENT)
    y += 45
    fh = font("seguisb.ttf", 46)
    for line in wrap(d, heading, fh, tw):
        d.text((tx, y), line, font=fh, fill=FG)
        y += 60
    y += 30
    fi = font("segoeui.ttf", 27)
    for it in items:
        lines = wrap(d, it, fi, tw - 40)
        d.ellipse([tx + 2, y + 14, tx + 12, y + 24], fill=ACCENT)
        for line in lines:
            d.text((tx + 32, y), line, font=fi, fill=FG)
            y += 38
        y += 12
    if footer:
        d.text((tx, cy + ch - 50), footer, font=font("seguisb.ttf", 28), fill=FG)
    return np.asarray(im)


def wrap(d, text, f, width):
    out, cur = [], ""
    for w in text.split():
        t = (cur + " " + w).strip()
        if d.textlength(t, font=f) <= width:
            cur = t
        else:
            out.append(cur)
            cur = w
    return out + [cur]


def divider(title, sub):
    im, d = canvas()
    centred(d, 440, title, font("seguisb.ttf", 64), FG)
    d.rectangle([(W - 120) // 2, 545, (W + 120) // 2, 550], fill=ACCENT)
    centred(d, 580, sub, font("segoeui.ttf", 30), MUTED)
    return np.asarray(im)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default=os.path.join(VID, "furuta_film.mp4"))
    ap.add_argument("--main", default=os.path.join(VID, "furuta_sync_v2_crop.mp4"))
    ap.add_argument("--disturbance", default=os.path.join(VID, "clip_disturbance.mp4"))
    ap.add_argument("--previews", default=os.path.join(ROOT, "video"))
    a = ap.parse_args()
    fps = cv2.VideoCapture(a.main).get(cv2.CAP_PROP_FPS)

    setup = Image.open(os.path.join(IMG, "furuta_setup.png"))
    pix = fitz.open(os.path.join(IMG, "furuta_wiring_col.pdf"))[0].get_pixmap(dpi=250)
    wiring = Image.frombytes("RGB", (pix.width, pix.height), pix.samples)

    cards = {
        "title": title_card(),
        "setup": figure_card(setup, "A low-cost Furuta pendulum", "The platform", [
            "(1) Wooden base", "(2) 3D-printed motor tower", "(3) NEMA 17 stepper motor",
            "(4) Limit switches and support", "(5) Arm housing", "(6) AS5600 encoder and magnet",
            "(7) Ø8 mm steel shaft and 608 bearing", "(8) Pendulum rod", "(9) Electronics (ESP32-S3, DRV8825, 7805)"],
            footer="Total cost of the components: BRL 215.59"),
        "wiring": figure_card(wiring, "Electronics and wiring", "The platform", [
            "ESP32-S3 microcontroller (240 MHz): runs the embedded controller every 20 ms",
            "DRV8825 driver and NEMA 17 stepper motor drive the arm",
            "AS5600 magnetic encoder measures the pendulum angle",
            "Two limit switches bound the arm travel",
            "12 V, 2 A supply and a 7805 regulator",
            "USB link to a PC, used to run the solvers in the loop"]),
        "dist": divider("Disturbance rejection",
                        "Manual taps on the balanced pendulum  ·  CHRONOS embedded on the ESP32-S3"),
        "end": title_card(closing=True),
    }

    writer = imageio_ffmpeg.write_frames(a.out, (W, H), fps=fps, codec="libx264", quality=None,
                                         output_params=["-crf", "18", "-preset", "medium", "-pix_fmt", "yuv420p"],
                                         macro_block_size=1)
    writer.send(None)
    n = 0
    bg = np.array(BG, np.float32)
    fade = int(round(0.5 * fps))

    def emit(frame, alpha=1.0):
        nonlocal n
        if alpha < 1:
            frame = (frame.astype(np.float32) * alpha + bg * (1 - alpha)).astype(np.uint8)
        writer.send(np.ascontiguousarray(frame))
        n += 1

    def still(img, secs):
        m = int(round(secs * fps))
        for i in range(m):
            emit(img, min(1.0, (i + 1) / fade, (m - i) / fade))

    def clip(path):
        cap = cv2.VideoCapture(path)
        m = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for i in range(m):
            ok, fr = cap.read()
            if not ok:
                break
            emit(fr[..., ::-1], min(1.0, (i + 1) / fade, (m - i) / fade))

    still(cards["title"], 6)
    still(cards["setup"], 8)
    still(cards["wiring"], 8)
    clip(a.main)
    still(cards["dist"], 3)
    clip(a.disturbance)
    still(cards["end"], 6)
    writer.close()
    for k, v in cards.items():                     # previews
        Image.fromarray(v).save(os.path.join(a.previews, f"card_{k}.png"))
    print(f"{a.out}: {n} frames, {n / fps:.1f} s")


if __name__ == "__main__":
    main()
