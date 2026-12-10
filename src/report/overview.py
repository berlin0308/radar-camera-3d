"""Method overview figure: the pipeline on one 16:9 page, with crops of the real results as thumbnails.

Usage:  python -m src.report.overview            -> figures/overview.png (and .pdf)
Every thumbnail is cropped from a figure this repo already makes; nothing is drawn by hand.
"""
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from PIL import Image

FIG = Path(__file__).resolve().parents[2] / "figures"
ORANGE, BLUE, GREY, INK, MUTE = "#e8711c", "#3a9ad9", "#8a99ab", "#10223a", "#51627a"

# (source figure, crop box in its pixels): the panel that shows each stage's output
THUMBS = {
    "arc": ("stage5_angle_bev_vs_lidar_15-49-40_14356.png", (95, 180, 860, 590)),
    "calib": ("calib_specular.png", (90, 85, 850, 690)),
    "walk": ("accum_jeep.png", (785, 60, 1425, 730)),
    "lidar": ("accum_jeep.png", (1515, 60, 2158, 730)),
    "dense": ("dense_scotty_1105.png", (1722, 36, 2040, 320)),
    "camera": ("day_night_scotty.png", (36, 40, 620, 328)),
    "grt": ("grt_vs_cfar_scotty_1103.png", (1230, 300, 1560, 482)),
}


def thumb(ax, key, x0, y0, x1, y1):
    """Draw a crop inside the box (x0, y0)-(x1, y1), keeping its aspect, centred."""
    f, box = THUMBS[key]
    im = Image.open(FIG / f).convert("RGB").crop(box)
    w, h = im.size
    s = min((x1 - x0) / w, (y1 - y0) / h)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    ax.imshow(im, extent=(cx - w * s / 2, cx + w * s / 2, cy + h * s / 2, cy - h * s / 2), zorder=3)
    ax.add_patch(plt.Rectangle((cx - w * s / 2, cy - h * s / 2), w * s, h * s, fill=False, ec="#cfd9e4", lw=1, zorder=4))


def box(ax, x, y, w, h, color, title, sub=None, sec=None, dashed=False, fill="white"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=12", fc=fill, ec=color,
                                lw=2.2, ls=(0, (5, 3)) if dashed else "-", zorder=2))
    ax.text(x + 16, y + 30, title, fontsize=15, fontweight="bold", color=INK, va="baseline", zorder=5)
    if sub:
        ax.text(x + 16, y + 54, sub, fontsize=11.5, color=MUTE, va="baseline", zorder=5)
    if sec:
        ax.text(x + w - 14, y + 30, sec, fontsize=11, color=GREY, ha="right", va="baseline", zorder=5)


def arrow(ax, pts, dashed=False, color=MUTE):
    xs, ys = zip(*pts)
    ax.plot(xs[:-1] + (xs[-1],), ys[:-1] + (ys[-1],), color=color, lw=1.8, ls=(0, (5, 3)) if dashed else "-",
            solid_capstyle="round", zorder=1)
    ax.annotate("", xy=pts[-1], xytext=pts[-2],
                arrowprops=dict(arrowstyle="-|>", color=color, lw=1.8, mutation_scale=16, shrinkA=0, shrinkB=0), zorder=1)


def main(out=FIG / "overview.png"):
    fig = plt.figure(figsize=(16, 9), dpi=150)
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_xlim(0, 1600)
    ax.set_ylim(900, 0)
    ax.axis("off")

    # inputs
    box(ax, 30, 60, 210, 170, ORANGE, "Radar", "77 GHz, raw, 20 Hz", fill="#fff4ea")
    ax.text(135, 165, "3 TX × 4 RX\n→ 8 in a row", fontsize=13, color=ORANGE, ha="center", va="center", zorder=5)
    box(ax, 30, 290, 210, 220, BLUE, "Camera", "fisheye, 30 fps", fill="#eaf5fc")
    thumb(ax, "camera", 46, 356, 224, 496)
    box(ax, 30, 580, 210, 230, GREY, "LiDAR", "truth and poses only", dashed=True, fill="#f3f5f8")
    thumb(ax, "lidar", 46, 650, 224, 796)

    # radar chain
    box(ax, 300, 40, 330, 300, ORANGE, "Radar chain", "my code, raw samples to points", "§2")
    for i, s in enumerate(["range", "Doppler", "angle", "CFAR"]):
        x = 316 + i * 76
        ax.add_patch(FancyBboxPatch((x, 112), 68, 30, boxstyle="round,pad=0,rounding_size=6", fc="#fff4ea", ec=ORANGE, lw=1.2, zorder=4))
        ax.text(x + 34, 127, s, fontsize=10.5, color=INK, ha="center", va="center", zorder=5)
        if i < 3:
            ax.text(x + 72, 127, "›", fontsize=13, color=ORANGE, ha="center", va="center", zorder=5)
    thumb(ax, "arc", 316, 156, 614, 300)
    ax.text(465, 325, "~12 points / frame (r, θ, v)", fontsize=11, color=ORANGE, ha="center", zorder=5)

    # learned model, for comparison only
    box(ax, 300, 590, 330, 220, GREY, "GRT, learned", "released model, run unchanged", "§7", dashed=True)
    thumb(ax, "grt", 316, 660, 614, 796)

    # calibration
    box(ax, 690, 250, 250, 300, INK, "Calibration", "a flat board is a mirror", "§3")
    thumb(ax, "calib", 706, 316, 924, 506)
    ax.text(815, 530, "radar → LiDAR → camera", fontsize=11.5, color=INK, ha="center", zorder=5)

    # two outputs
    box(ax, 1000, 40, 570, 300, ORANGE, "Walking: a 3D point cloud", "poses from the LiDAR; keep points whose Doppler fits my motion", "§4")
    thumb(ax, "walk", 1016, 108, 1554, 326)
    box(ax, 1000, 390, 570, 290, BLUE, "Standing: a dense depth map", "radar seeds on one image row, filled by the image; 1 or 7 heights", "§5–6")
    thumb(ax, "dense", 1016, 458, 1554, 668)

    # scoring
    box(ax, 690, 740, 880, 90, GREY, "Scored against the LiDAR", dashed=True, fill="#f3f5f8")
    ax.text(706, 808, "points within 0.5 m  ·  LiDAR covered  ·  depth error  ·  share of the outline kept", fontsize=12, color=MUTE, zorder=5)

    # arrows
    arrow(ax, [(240, 145), (298, 145)])
    arrow(ax, [(270, 145), (270, 700), (298, 700)], dashed=True)
    arrow(ax, [(630, 190), (660, 190), (660, 330), (688, 330)])
    arrow(ax, [(240, 400), (688, 400)])
    arrow(ax, [(940, 330), (970, 330), (970, 190), (998, 190)])
    arrow(ax, [(940, 470), (998, 470)])
    arrow(ax, [(240, 470), (252, 470), (252, 570), (965, 570), (965, 620), (998, 620)], color=BLUE)
    arrow(ax, [(1285, 680), (1285, 738)])
    arrow(ax, [(630, 785), (688, 785)], dashed=True, color=GREY)
    arrow(ax, [(135, 810), (135, 862), (720, 862), (720, 832)], dashed=True, color=GREY)

    ax.text(30, 30, "Radar points through one chain and one calibration; two outputs, both scored against the LiDAR",
            fontsize=13, color=MUTE, va="baseline")
    fig.savefig(out, dpi=150, facecolor="white")
    fig.savefig(out.with_suffix(".pdf"), facecolor="white")
    print("wrote", out)


if __name__ == "__main__":
    main()
