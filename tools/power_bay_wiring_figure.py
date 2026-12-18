#!/usr/bin/env python3
"""The power bay's wiring diagram: docs/img/power_bay_wiring.png (docs/power-bay-wiring.md).

    python tools/power_bay_wiring_figure.py [out.png]
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle

RED, BLACK, TAP, SIG = "#c62828", "#1a1a1a", "#1565c0", "#6a1b9a"
HEAVY, LIGHT = 4.2, 1.8


def block(ax, x, y, w, h, title, sub="", fc="#eef2f5", ec="#37474f", tx=None, ty=None, ha="center"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12", fc=fc, ec=ec, lw=1.6))
    tx = x + w / 2 if tx is None else tx
    ty = y + h - 0.25 if ty is None else ty
    ax.text(tx, ty, title, ha=ha, va="top", fontsize=13, weight="bold", color="#102027")
    if sub:
        ax.text(tx, ty - 0.4, sub, ha=ha, va="top", fontsize=9.5, color="#455a64")


def pad(ax, x, y, name, side, color="#102027"):
    ax.plot([x], [y], "o", ms=9, mfc="#ffd54f", mec="#5d4037", mew=1.2, zorder=5)
    dx, ha = {"l": (0.16, "left"), "r": (-0.16, "right")}.get(side, (0, "center"))
    dy, va = {"t": (-0.2, "top"), "b": (0.2, "bottom")}.get(side, (0, "center"))
    ax.text(x + dx, y + dy, name, ha=ha, va=va, fontsize=10.5, weight="bold", color=color, zorder=6)


def wire(ax, pts, color, lw, label=None, at=None, **kw):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=3)
    if label:
        ax.text(*at, label, fontsize=9.5, color=color, ha=kw.get("ha", "center"), va=kw.get("va", "bottom"),
                bbox=dict(fc="white", ec="none", pad=1.2), zorder=4)


def connector(ax, x, y, label, vertical=True, ha="left"):
    w, h = (0.46, 0.2) if vertical else (0.2, 0.46)
    for k in (-1, 1):
        ox, oy = (0, k * h * 0.55) if vertical else (k * w * 0.55, 0)
        ax.add_patch(Rectangle((x - w / 2 + ox, y - h / 2 + oy), w, h, fc="#fff3e0", ec="#e65100", lw=1.4, zorder=6))
    ax.text(x + (0.38 if ha == "left" else -0.38), y, label, fontsize=9.5, color="#bf360c", ha=ha, va="center")


def lever_nut(ax, x, y):
    """A WAGO 221 lever-nut joining a wire at (x, y)."""
    ax.add_patch(FancyBboxPatch((x - 0.26, y - 0.15), 0.52, 0.3, boxstyle="round,pad=0.01,rounding_size=0.06",
                                fc="#ffcc80", ec="#e65100", lw=1.4, zorder=6))
    for dx in (-0.11, 0.11):
        ax.add_patch(Rectangle((x + dx - 0.05, y + 0.15), 0.1, 0.09, fc="#e65100", ec="none", zorder=6))


def switch(ax, x0, x1, y, color, lw):
    """An open switch drawn between x0 and x1 at height y."""
    ax.plot([x0, x1], [y, y], "o", ms=7, mfc="white", mec=color, mew=1.8, zorder=6)
    ax.plot([x0, x1 - 0.08], [y, y + 0.34], color=color, lw=lw * 0.7, solid_capstyle="round", zorder=5)


def hop(ax, x, y_top, y_bot, y_cross, color, lw, r=0.14):
    """A vertical wire from y_top down to y_bot that hops over a wire it crosses at y_cross."""
    import numpy as np
    t = np.linspace(np.pi / 2, -np.pi / 2, 24)
    ax.plot([x, x], [y_top, y_cross + r], color=color, lw=lw, solid_capstyle="round", zorder=4)
    ax.plot(x + r * np.cos(t), y_cross + r * np.sin(t), color=color, lw=lw, zorder=4)
    ax.plot([x, x], [y_cross - r, y_bot], color=color, lw=lw, solid_capstyle="round", zorder=4)


def draw(out):
    fig, ax = plt.subplots(figsize=(16, 10.9), dpi=130)
    ax.set_xlim(0, 16)
    ax.set_ylim(-0.3, 10.6)
    ax.axis("off")

    block(ax, 0.4, 3.0, 2.3, 3.6, "Pack", "3S LiPo", fc="#fff8e1")
    block(ax, 4.6, 2.4, 5.0, 4.8, "Power lite", "the power board", tx=4.85, ha="left")
    block(ax, 12.0, 2.4, 3.6, 4.8, "Protection board", "PCB-LI3S10A", tx=15.4, ha="right")
    block(ax, 5.6, 8.3, 4.2, 2.0, "Main switch", "20 A toggle, in the switch pod", fc="#f1f8e9")
    block(ax, 10.3, 8.3, 4.6, 2.0, "Activation button", "push-button, in the pod's guard pocket", fc="#f1f8e9")
    block(ax, 5.6, -0.15, 5.0, 1.5, "E-stop", "toggle, in the switch pod", fc="#f1f8e9", tx=9.0, ty=1.0)

    # pack -> power lite
    pad(ax, 2.7, 6.0, "+", "r")
    pad(ax, 2.7, 5.4, "\u2212", "r")
    pad(ax, 4.6, 6.0, "J1 +", "l")
    pad(ax, 4.6, 5.4, "J1 \u2212", "l")
    wire(ax, [(2.7, 6.0), (4.6, 6.0)], RED, HEAVY, "XT60", (3.65, 6.1))
    wire(ax, [(2.7, 5.4), (4.6, 5.4)], BLACK, HEAVY)
    pad(ax, 2.7, 3.6, "balance plug", "r")
    pad(ax, 4.6, 3.6, "J2", "l")
    wire(ax, [(2.7, 3.6), (4.6, 3.6)], TAP, LIGHT, "balance extension", (3.65, 3.7))

    # main switch
    xa, xc = 7.0, 8.4
    pad(ax, xa, 7.2, "W6", "t")
    pad(ax, xc, 7.2, "W7", "t")
    wire(ax, [(xa, 7.2), (xa, 8.75)], RED, HEAVY)
    wire(ax, [(xc, 7.2), (xc, 8.75)], RED, HEAVY)
    switch(ax, xa, xc, 8.75, RED, HEAVY)
    connector(ax, xa, 7.8, "", vertical=True)
    connector(ax, xc, 7.8, "large inline connector", vertical=True)
    ax.text(xa - 0.38, 7.8, "14 AWG red pair", fontsize=9.5, color=RED, ha="right", va="center")
    ax.text(xa, 6.55, "pack +\nlive, not fused", fontsize=8.5, color=RED, ha="center", va="top")
    ax.text(xc, 6.55, "switched +", fontsize=8.5, color=RED, ha="center", va="top")
    ax.text(7.1, 4.95, "W7 feeds fuse F1 (15 A): relay K1 and the servos;\n"
            "and fuse F2 (3 A): the General Driver, the Pi and J11", fontsize=9, color="#455a64", ha="center",
            va="center")

    # power lite <-> protection board
    x0, x1 = 9.6, 12.0
    pad(ax, x0, 6.4, "W1", "r")
    pad(ax, x0, 5.7, "W2", "r")
    pad(ax, x1, 6.4, "B\u2212", "l")
    pad(ax, x1, 5.7, "P\u2212", "l")
    wire(ax, [(x0, 6.4), (x1, 6.4)], BLACK, HEAVY)
    wire(ax, [(x0, 5.7), (x1, 5.7)], BLACK, HEAVY)
    xw = 10.45
    lever_nut(ax, xw, 6.4)
    lever_nut(ax, xw, 5.7)
    ax.text(xw, 5.4, "14 AWG black,", fontsize=9.5, color=BLACK, ha="center", va="top")
    ax.text(xw, 5.12, "WAGO 221 lever-nuts", fontsize=9.5, color="#bf360c", ha="center", va="top")
    ax.text(x0 - 0.62, 5.7, "the robot's ground =", fontsize=8.5, color="#455a64", ha="right", va="center")
    for y, w, b, v in ((4.4, "W3", "B2", "one cell, 3.7 V"), (3.8, "W4", "B3", "two cells, 7.4 V"),
                       (3.2, "W5", "B4", "the pack +, 11.1 V")):
        pad(ax, x0, y, w, "r")
        pad(ax, x1, y, b, "l")
        wire(ax, [(x0, y), (x1, y)], TAP, LIGHT, v, (10.8, y + 0.06))
    ax.text(10.8, 2.95, "24 AWG, three wires", fontsize=9.5, color=TAP, ha="center", va="top")
    ax.plot([x1], [2.75], "o", ms=9, mfc="white", mec="#9e9e9e", mew=1.2, zorder=5)
    ax.text(x1 + 0.16, 2.75, "B1: leave empty", fontsize=9.5, color="#757575", va="center")
    ax.text(14.2, 4.6, "in the pack's\nnegative lead;\noff until activated", fontsize=9, color="#455a64", ha="center")

    # activation button: across B- and P-, through 470 ohm
    xb, xp, xn, ysw = 11.6, 11.15, 13.3, 8.75
    for x, y in ((xb, 6.4), (xp, 5.7)):
        ax.plot([x], [y], "o", ms=6.5, color=SIG, zorder=7)
    wire(ax, [(xb, 6.4), (xb, ysw)], SIG, LIGHT)                      # COM .. B-
    hop(ax, xp, 7.45, 5.7, 6.4, SIG, LIGHT)                           # .. P-, over the B- wire
    wire(ax, [(xp, 7.45), (xn, 7.45), (xn, ysw)], SIG, LIGHT)         # NO, through the resistor
    switch(ax, xb, xn, ysw, SIG, HEAVY * 0.6)
    ax.text(xb - 0.12, ysw + 0.2, "COM", fontsize=9, color=SIG, ha="right", va="bottom")
    ax.text(xn + 0.12, ysw + 0.2, "NO", fontsize=9, color=SIG, ha="left", va="bottom")
    ax.add_patch(Rectangle((xn - 0.22, 7.72), 0.44, 0.62, fc="#f3e5f5", ec=SIG, lw=1.6, zorder=6))
    ax.text(xn + 0.36, 8.03, "470 \u03a9, at the NO lug", fontsize=9.5, color=SIG, va="center")
    connector(ax, xp, 6.95, "", vertical=True)
    connector(ax, xb, 6.95, "", vertical=True)
    ax.text(xp - 0.38, 6.95, "small inline\nconnector", fontsize=9.5, color="#bf360c", ha="right", va="center")
    ax.text(12.35, 7.55, "24 AWG pair", fontsize=9.5, color=SIG, ha="center", va="bottom")

    # E-stop on J11
    xe, xf, ye = 6.5, 7.3, 0.35
    pad(ax, xe, 2.4, "", "b")
    pad(ax, xf, 2.4, "", "b")
    ax.text((xe + xf) / 2, 2.62, "J11", ha="center", va="bottom", fontsize=10.5, weight="bold", color="#102027")
    wire(ax, [(xe, 2.4), (xe, ye)], SIG, LIGHT)
    wire(ax, [(xf, 2.4), (xf, ye)], SIG, LIGHT)
    switch(ax, xe, xf, ye, SIG, HEAVY * 0.6)
    ax.text(xe - 0.14, ye, "lug 2", fontsize=9, color=SIG, ha="right", va="center")
    ax.text(xf + 0.14, ye, "lug 3", fontsize=9, color=SIG, ha="left", va="center")
    ax.text(xf + 0.25, 1.85, "24\u201326 AWG pair, PHR-2 plug", fontsize=9.5, color=SIG, ha="left", va="center")

    # legend
    lx, ly = 0.5, 10.2
    for i, (c, lw, t) in enumerate(((RED, HEAVY, "14 AWG red: pack +"),
                                    (BLACK, HEAVY, "14 AWG black: pack \u2212, ground"),
                                    (TAP, LIGHT, "24 AWG: cell taps"), (SIG, LIGHT, "24 AWG: button, E-stop"))):
        ax.plot([lx, lx + 0.7], [ly - i * 0.36] * 2, color=c, lw=lw, solid_capstyle="round")
        ax.text(lx + 0.85, ly - i * 0.36, t, fontsize=9.5, va="center", color="#263238")
    ax.plot([lx + 0.35], [ly - 4 * 0.36], "o", ms=9, mfc="#ffd54f", mec="#5d4037", mew=1.2)
    ax.text(lx + 0.85, ly - 4 * 0.36, "a solder pad or connector", fontsize=9.5, va="center", color="#263238")
    ax.add_patch(Rectangle((lx + 0.12, ly - 5 * 0.36 - 0.1), 0.46, 0.2, fc="#fff3e0", ec="#e65100", lw=1.4))
    ax.text(lx + 0.85, ly - 5 * 0.36, "an inline connector:\nunplug it to take the cap off", fontsize=9.5,
            va="center", color="#263238")
    lever_nut(ax, lx + 0.35, ly - 6.4 * 0.36)
    ax.text(lx + 0.85, ly - 6.4 * 0.36, "a lever-nut: lift the levers\nto free the protection board", fontsize=9.5,
            va="center", color="#263238")

    fig.savefig(out, bbox_inches="tight", pad_inches=0.15, facecolor="white")
    plt.close(fig)
    return out


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    print("wrote", draw(sys.argv[1] if len(sys.argv) > 1 else root / "docs" / "img" / "power_bay_wiring.png"))
