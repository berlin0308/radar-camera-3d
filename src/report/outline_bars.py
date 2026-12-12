"""Bar chart of the outline test for the talk: share of the statue's outline each fill keeps.

Numbers are the two day takes of 11/05 (report Table 5). Bars are the mean of the two takes,
dots are the single takes. Run as: python -m src.report.outline_bars
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FIG = Path(__file__).resolve().parents[2] / "figures"
ORANGE, BLUE, INK, MUTE, GRID = "#e8711c", "#3a9ad9", "#10223a", "#51627a", "#d9e2ec"

FILLS = ["Nearest column", "Gaussian", "Joint bilateral", "Edge-aware\nleast squares"]
DISTINCT = [(59, 58), (66, 68), (67, 57), (77, 78)]
SIMILAR = [(46, 47), (46, 46), (46, 44), (46, 46)]
CONSTANT = 46.5


def main():
    plt.rcParams.update({"font.size": 20, "font.family": "DejaVu Sans"})
    fig, ax = plt.subplots(figsize=(16, 9), dpi=150)
    h = 0.34
    for i, (d, s) in enumerate(zip(DISTINCT, SIMILAR)):
        y = len(FILLS) - 1 - i
        for takes, off, colour in ((d, h / 2 + 0.02, ORANGE), (s, -h / 2 - 0.02, BLUE)):
            mean = sum(takes) / 2
            ax.barh(y + off, mean, height=h, color=colour, zorder=2)
            ax.plot(takes, [y + off] * 2, "o", ms=9, mfc="white", mec=INK, mew=1.6, zorder=3)
            label = f"{takes[0]}%" if takes[0] == takes[1] else f"{min(takes)}-{max(takes)}%"
            ax.text(max(takes) + 1.5, y + off, label, va="center", ha="left", color=INK, fontsize=20)
    ax.axvline(CONSTANT, color=INK, ls="--", lw=2, zorder=4)
    ax.text(CONSTANT + 0.8, len(FILLS) - 0.42, "one constant depth: 46-47%", color=INK, fontsize=18, va="bottom")
    ax.set_yticks(range(len(FILLS)))
    ax.set_yticklabels(FILLS[::-1], color=INK)
    ax.set_xlim(0, 100)
    ax.set_ylim(-0.6, len(FILLS) - 0.1)
    ax.set_xticks([0, 25, 50, 75, 100])
    ax.set_xticklabels(["0%", "25%", "50%", "75%", "100%"], color=MUTE)
    ax.set_xlabel("share of the outline on the correct side", color=MUTE)
    ax.grid(axis="x", color=GRID, lw=1, zorder=0)
    ax.tick_params(length=0)
    for side in ("top", "right", "left", "bottom"):
        ax.spines[side].set_visible(False)
    handles = [plt.Rectangle((0, 0), 1, 1, color=ORANGE), plt.Rectangle((0, 0), 1, 1, color=BLUE),
               plt.Line2D([], [], marker="o", ls="", ms=9, mfc="white", mec=INK, mew=1.6)]
    ax.legend(handles, ["outline differs in colour from the background (bronze on window frames)",
                        "outline looks like the background (stone on stone)", "single take"],
              loc="upper left", bbox_to_anchor=(-0.01, -0.13), frameon=False, fontsize=17)
    ax.set_title("How much of the statue's outline each fill keeps (two day takes)", color=INK, loc="left", pad=18)
    fig.subplots_adjust(left=0.16, right=0.96, top=0.9, bottom=0.3)
    fig.savefig(FIG / "outline_bars.png")
    fig.savefig(FIG / "outline_bars.pdf")


if __name__ == "__main__":
    main()
