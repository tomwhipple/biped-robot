"""The torso's figures, drawn from torso_v9's own numbers.

torso_v9_boards.png: three views of the boards as they sit in the torso: the
computer bay from the front, the back bay from the rear (door off), and a
section from the robot's right. Each board's connectors are drawn where
torso_v9's stand-ins put them.

torso_v9_order.png: the order the torso goes together in, one section per step
of torso_screws_v9.ORDER: what is in place, what the step adds, its screws and
the way the driver comes, and what must not go on before them (access()).

    .venv/bin/python cad/v6/torso_figures_v9.py      # build/v6/renders/torso_v9_boards.png, torso_v9_order.png
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", ".."))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

import dimensions_v6 as V  # noqa: E402
import paths  # noqa: E402
import torso_v9 as T  # noqa: E402

D = V.D
OUT = os.path.join(paths.BUILD, "v6", "renders", "torso_v9_boards.png")

INK, MUTED = "#1f2933", "#6b7280"
SHELL, PCB, PART, PACK, HOT = "#e5e7eb", "#2f855a", "#cbd5e1", "#4b5563", "#c2410c"


def rect(ax, a0, a1, b0, b1, fc, ec=INK, lw=0.8, ls="-", z=2, alpha=1.0):
    ax.add_patch(Rectangle((min(a0, a1), min(b0, b1)), abs(a1 - a0), abs(b1 - b0), fc=fc, ec=ec, lw=lw, ls=ls, zorder=z, alpha=alpha))


def note(ax, text, xy, to, ha="center", va="center", color=INK, size=7.5):
    ax.annotate(text, xy=xy, xytext=to, ha=ha, va=va, fontsize=size, color=color, zorder=9,
                arrowprops=dict(arrowstyle="-", lw=0.6, color=MUTED, shrinkA=1, shrinkB=1))


def label(ax, text, x, y, size=7.5, color=INK, **k):
    ax.text(x, y, text, ha=k.pop("ha", "center"), va=k.pop("va", "center"), fontsize=size, color=color, zorder=9, **k)


def frame(ax, title, sub, xl, yl):
    ax.set_aspect("equal")
    ax.set_xlim(*xl)
    ax.set_ylim(*yl)
    ax.axis("off")
    ax.set_title(title + "\n", fontsize=10.5, color=INK, loc="left", pad=2)
    ax.text(0, 1.0, sub, transform=ax.transAxes, fontsize=8, color=MUTED, va="bottom")


def front(ax):
    """Looking aft at the computer bay, front cover off: the robot's left is on the right."""
    frame(ax, "Computer bay, from the front", "front cover off; robot's left is on the right", (-98, 98), (-98, 90))
    rect(ax, -T.HY, T.HY, T.ZC, T.TOP, SHELL, z=0)
    rect(ax, -T.PHW, T.PHW, T.ZB, T.ZC, "#f3f4f6", z=0)
    label(ax, "pelvis: the hip-yaw servos, cases forward", 0, (T.ZB + T.ZC) / 2, color=MUTED)
    y0, y1 = T.PI_Y0, T.PI_Y0 + V.PI_OUTLINE[0]
    rect(ax, y0, y1, T.PI_Z0, T.PI_Z1, "none", ec=PCB, lw=1.4, ls="--", z=3)
    rect(ax, *T.GD_Y, *T.GD_Z, PCB, alpha=0.88)
    rect(ax, *T.TAB_Y, T.PI_Z1 - 1, T.TAB_Z1, PCB, alpha=0.88)
    label(ax, "General Driver\n(parts face\nforward)", T.GD_Y[0] + 17, T.GD_Z[0] + 13, color="white", size=7.5)
    rect(ax, T.GD_Y[0] + .5, T.GD_Y[0] + 20, T.GD_Z[1] - 26, T.GD_Z[1] - 8, PART)
    label(ax, "ESP32", T.GD_Y[0] + 10, T.GD_Z[1] - 17, size=7)
    gz = T.GD_Z[0]
    for (u0, u1), name in ((D.BOARD_GD_U_INLET, "H1 power in"), (D.BOARD_GD_U_USB, "USB-C (ESP32)"), (D.BOARD_GD_U_LIDAR, "USB-C (LIDAR)")):
        rect(ax, T.GD_Y[1] - 8, T.GD_Y[1] + 1, gz + u0, gz + u1, PART)
        note(ax, name, (T.GD_Y[1] + 1, gz + (u0 + u1) / 2), (66, gz + (u0 + u1) / 2 + 22), ha="left")
    for u0, name in ((1.5, "H5: data to power lite J8"), (13.5, "H6 (empty)")):
        rect(ax, T.GD_Y[1] - 27.5, T.GD_Y[1] - 22.5, gz + u0, gz + u0 + 10.5, HOT if u0 < 5 else PART)
        note(ax, name, (T.GD_Y[1] - 25, gz + u0 + 2), (66, T.ZC - 21 + u0), ha="left")
    note(ax, "spare 40-pin socket\n(on the tab, mouth aft)", (sum(T.TAB_Y) / 2, T.TAB_Z1 - 2), (-34, T.TOP + 22))
    note(ax, "Pi 4B behind (dashed):\n40-pin header along its top edge", (y1 - 6, T.PI_Z1 - 3), (50, T.TOP + 22))
    note(ax, "Pi USB + Ethernet\n(door in the left side)", (y1, T.PI_Z0 + 30), (66, T.PI_Z0 + 8), ha="left")
    note(ax, "Pi microSD\n(door in the right side)", (y0 - 2, T.PI_Z0 + 28), (-66, T.PI_Z0 + 28), ha="right")
    note(ax, "Pi bottom edge: USB-C (unused), HDMI,\ncamera ribbon, 3.5 mm audio jack (points down)", (y0 + 54, T.PI_Z0), (-10, T.ZB - 12))
    label(ax, "deck", 0, T.TOP + 4, color=MUTED)


def rear(ax):
    """Looking forward into the back bay, rear door off: the robot's left is on the left."""
    frame(ax, "Back bay, from the rear", "rear door off; robot's left is on the left", (-98, 98), (-98, 90))
    m = lambda y: -y                                                   # noqa: E731
    rect(ax, -T.HY, T.HY, T.ZB, T.TOP, SHELL, z=0)
    rect(ax, m(-V.BATT_HY), m(V.BATT_HY), T.PF, T.PTOP, PACK)
    label(ax, "pack, on edge (strap round it)", 0, (T.PF + T.PTOP) / 2, color="white", size=8)
    pl0, pl1 = T.PL_Y0, T.PL_Y0 + V.PWRB_OUTLINE[0]
    rect(ax, m(pl0), m(pl1), T.PLB, T.PLB + V.PWRB_OUTLINE[1], PCB, alpha=0.88)
    where = {}
    for ref, bx0, bx1, by0, by1, _h in V.PWRB_PARTS:
        (ya, za), (yb, zb) = T.pl_yz(bx0, by0), T.pl_yz(bx1, by1)
        rect(ax, m(ya), m(yb), za, zb, HOT if ref in ("J4-J8", "J1") else PART)
        where[ref] = (m((ya + yb) / 2), (za + zb) / 2)
    for ref in ("K1", "C1"):
        label(ax, ref, *where[ref], size=7)
    note(ax, "power lite: parts face aft,\nJ3's edge up", (m(pl1) + 4, T.PLB + 60), (-66, T.PLB + 44), ha="right")
    note(ax, "J4-J8: servo branches + data\n(J4 lowest), robot's left edge", where["J4-J8"], (-66, T.PLB + 6), ha="right")
    note(ax, "J1: pack plug (XT60),\npulls off to the right", where["J1"], (66, T.PLB + 4), ha="left")
    note(ax, "J2: balance", where["J2"], (66, T.PLB + 40), ha="left")
    note(ax, "F1, F2", where["F1 fuse"], (66, T.PLB + 24), ha="left")
    note(ax, "J3: power to the\nGeneral Driver's H1", where["J3"], (66, T.TOP + 24), ha="left")
    note(ax, "J11, J12", where["J12"], (8, T.TOP + 30))
    rect(ax, m(T.BMS_Y[0]), m(T.BMS_Y[1]), *T.BMS_Z, "none", ec=HOT, lw=1.3, ls="--", z=5)
    note(ax, "protection board behind (dashed):\non the carrier's forward face", (m(T.BMS_Y[0]) + 8, T.BMS_Z[0] + 3), (40, T.ZB - 6))
    for n, name in (("main", "main"), ("button", "button"), ("estop", "E-stop")):
        y = T.SWY[n]
        rect(ax, m(y - 5), m(y + 5), T.TOP - 2, T.TOP + 9, PART)
        label(ax, name, m(y), T.TOP + 13, size=7)
    note(ax, "M3 thumbscrew", (m(T.KY), T.KZ), (-66, T.TOP + 24), ha="right")


def section(ax):
    """Seen from the robot's right: forward is to the right."""
    frame(ax, "Section, from the robot's right", "forward is to the right", (-80, 64), (-98, 90))
    rect(ax, T.XA - T.W, T.XA, T.ZB, T.TOP + 12, SHELL)
    rect(ax, T.XF, T.XF + T.W, T.ZC, T.TOP - T.W, SHELL)
    rect(ax, T.ROOF_X0, T.XF + T.W, T.TOP - T.W, T.TOP, SHELL)
    rect(ax, *T.PAN_X, T.TOP - T.W, T.TOP, SHELL)
    rect(ax, *T.BK, T.ZC, T.TOP - T.W, SHELL)
    rect(ax, T.XA, T.BK[0], T.ZB, T.ZB + T.W, SHELL)
    rect(ax, *T.PEL_X, T.ZB, T.ZC, "#f3f4f6")
    label(ax, "hip-yaw\nservo", sum(T.PEL_X) / 2, (T.ZB + T.ZC) / 2, color=MUTED)
    rect(ax, *T.PACK_X, T.PF, T.PTOP, PACK)
    label(ax, "pack", sum(T.PACK_X) / 2, (T.PF + T.PTOP) / 2, color="white", size=8)
    zl0, zl1 = T.PLB, T.PLB + V.PWRB_OUTLINE[1]
    rect(ax, T.XP, T.XP + V.PWRB_T, zl0, zl1, PCB)
    rect(ax, T.XP - V.PWRB_COMP, T.XP, zl0 + 9, zl0 + 35, PART, alpha=0.7)
    rect(ax, *T.CAR, zl0, zl1, "#9ca3af")
    rect(ax, T.CAR[1], T.CAR[1] + V.PCM_H, *T.BMS_Z, HOT)
    rect(ax, T.PI_X0, T.PI_X1, T.PI_Z0, T.PI_Z1, PCB)
    rect(ax, T.GD_X0, T.GD_X1, T.GD_Z[0], T.TAB_Z1, PCB)
    rect(ax, T.GD_X1, T.GD_X1 + D.BOARD_GD_COMP, T.GD_Z[0] + 2, T.GD_Z[1] - 4, PART, alpha=0.7)
    rect(ax, T.SWX - 5, T.SWX + 5, T.TOP - 14, T.TOP + 9, PART)
    zt = T.TOP + 22
    for text, x, z, tx in (("rear door", T.XA - T.W / 2, T.TOP + 12, -66), ("switches", T.SWX, T.TOP + 9, -46),
                           ("power lite", T.XP, zl1, -28), ("carrier", sum(T.CAR) / 2, zl1, -10),
                           ("bulkhead", sum(T.BK) / 2, T.TOP - T.W, 6), ("Pi 4B", T.PI_X0, T.PI_Z1, 20),
                           ("General\nDriver", T.GD_X0, T.TAB_Z1, 36), ("front\ncover", T.XF + T.W / 2, T.TOP - T.W, 54)):
        note(ax, text, (x, z), (tx, zt + (11 if tx in (-46, -10, 20, 54) else 0)), size=7)
    note(ax, "protection board", (T.CAR[1] + V.PCM_H, T.BMS_Z[0] + 4), (-34, T.ZB - 9))
    note(ax, "K1 (tallest part)", (T.XP - V.PWRB_COMP, zl0 + 12), (-58, T.ZB - 18))
    note(ax, f"{V.HAT_GAP:.0f} mm between the boards", ((T.PI_X1 + T.GD_X0) / 2, T.PI_Z0 + 10), (26, T.ZB - 18))


ADD, SCREW = "#f59e0b", "#b91c1c"
NAMES = {"pelvis_v9": "pelvis", "frame_v9": "frame", "tray_v9": "tray", "roof_v9": "deck", "switch_panel_v9": "switch panel",
         "rear_door_v9": "rear door", "front_cover_v9": "front cover", "bms_carrier_v9": "carrier", "bms_holder_v9": "holder",
         "bms": "protection board", "sd_door_v9": "microSD door", "usb_door_v9": "USB door", "pi4": "Pi", "general_driver": "General Driver",
         "power_lite": "power lite", "pack": "pack", "yaw_servos": "yaw servos", "yaw_bearing_housing": "bearing housing",
         "shoulder_girdle_v6": "girdle", "neck_floor": "neck floor", "main_switch": "main switch", "estop": "E-stop", "button": "button",
         "stack_standoffs": "standoffs"}


def _outline(name, S):
    """[(x0, x1, z0, z1)] of a part in the section: its walls where a box would hide what is inside it."""
    t = T.TOP - T.W
    if name == "frame_v9":
        return [(*T.BK, T.ZC, t), (T.BK[0], T.XF, T.ZC, T.ZC + .8), (T.DS, T.XF, t - .8, t)]
    if name == "tray_v9":
        return [(T.XA, T.BK[0], T.ZB, T.ZB + T.W), (*T.TW, T.ZB, T.LAP)]
    if name == "pelvis_v9":
        return [(*T.PEL_X, T.ZC - T.W, T.ZC), (T.PEL_X[0], T.PEL_X[0] + T.W, T.ZB, T.ZC), (T.PEL_X[1] - T.W, T.PEL_X[1], T.ZB, T.ZC)]
    if name == "rear_door_v9":
        return [(T.XA - T.W, T.XA, T.ZB, T.TOP + 12)]
    if name == "front_cover_v9":
        return [(T.XF, T.XF + T.W, T.COV_P[0][1] - 4.6, t - .2)]
    if name == "shoulder_girdle_v6":
        b = S[name].bounding_box()
        return [(b.min.X, b.max.X, T.TOP, T.TOP + 4.0)]
    if name.endswith("_door_v9") or name in ("stack_standoffs", "main_switch", "estop", "button", "neck_floor") or name.startswith("plug_"):
        return []
    b = S[name].bounding_box()
    return [(b.min.X, b.max.X, b.min.Z, b.max.Z)]


def order_panel(ax, row, there, S, screws, n):
    import torso_screws_v9 as X
    ax.set_aspect("equal")
    ax.set_xlim(-84, 62)
    ax.set_ylim(-98, 84)
    ax.axis("off")
    adds = [a for a in row["adds"] if a in S]
    for name in there:
        if name not in adds:
            for x0, x1, z0, z1 in _outline(name, S):
                rect(ax, x0, x1, z0, z1, SHELL, ec="#9ca3af", lw=0.5, z=1)
    for name in adds:
        if name not in row.get("before", ()):
            for x0, x1, z0, z1 in _outline(name, S):
                rect(ax, x0, x1, z0, z1, ADD, ec=INK, lw=0.7, z=2, alpha=0.9)
    mine = [sc for sc in screws if sc["joint"] in row["joints"]]
    seen = set()
    for sc in mine:
        (x, _, z), (ax_, ay, az) = sc["pos"], sc["axis"]
        key = (round(x, 1), round(z, 1), sc["axis"])
        if key in seen:
            continue
        seen.add(key)
        if ay:
            ax.plot([x], [z], marker="o", ms=6, mfc="none", mec=SCREW, mew=1.6, zorder=8)
            ax.plot([x], [z], marker=".", ms=3, color=SCREW, zorder=8)
        else:
            ax.annotate("", xy=(x, z), xytext=(x - 20 * ax_, z - 20 * az), zorder=8,
                        arrowprops=dict(arrowstyle="-|>", lw=1.6, color=SCREW, shrinkA=0, shrinkB=0, mutation_scale=9))
    sc = mine[0]
    how = "by hand" if sc["head"] in X.BY_HAND else f"{row['driver']:g} mm driver, from {' and '.join(dict.fromkeys(X.FROM[s['axis']] for s in mine))}"
    import textwrap
    title = textwrap.wrap(f"{n}.  §{row['step']}  {row['title'][0].upper() + row['title'][1:]}", 46)
    ax.set_title("\n".join(title + [""] * (2 - len(title))), fontsize=9.5, color=INK, loc="left", pad=16)
    ax.text(0, 1.005, f"{row['n']} × {X.label(sc)};  {how}", transform=ax.transAxes, fontsize=7.6, color=SCREW, va="bottom")
    waits = [NAMES.get(w, w) for w in row["waits"] if not w.startswith("plug_")]
    if row.get("bench"):
        ax.text(0, -0.02, "on the bench, before the carrier goes in", transform=ax.transAxes, fontsize=7.6, color=MUTED, va="top")
    elif waits:
        ax.text(0, -0.02, "before: " + ", ".join(waits), transform=ax.transAxes, fontsize=7.6, color=MUTED, va="top")


def order():
    """One section (from the robot's right, forward to the right) per step that drives screws."""
    import torso_screws_v9 as X
    S = X.solids()
    screws = X.SCREWS()
    rows = [r for r in X.access(S, screws) if r["step"] != "-"]
    fig, axes = plt.subplots(3, 5, figsize=(21.0, 15.0), dpi=120)
    axes = axes.ravel()
    there, k = [], 0
    for o in X.ORDER:
        row = next((r for r in rows if r["title"] == o["title"]), None)
        now = [n for n in o["adds"] if n in S] if o.get("bench") else there + [n for n in o["adds"] if n in S and n not in there]
        if row is not None:
            order_panel(axes[k], row, now, S, screws, k + 1)
            k += 1
        if not o.get("bench"):
            there = now
    for ax in axes[k:]:
        ax.axis("off")
    ax = axes[-1]
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    rect(ax, .04, .12, .80, .86, ADD)
    ax.text(.16, .83, "goes on in this step", fontsize=9, va="center", color=INK)
    rect(ax, .04, .12, .68, .74, SHELL, ec="#9ca3af")
    ax.text(.16, .71, "already in place", fontsize=9, va="center", color=INK)
    ax.annotate("", xy=(.12, .59), xytext=(.04, .59), arrowprops=dict(arrowstyle="-|>", lw=1.6, color=SCREW, mutation_scale=9))
    ax.text(.16, .59, "a screw: the driver comes this way", fontsize=9, va="center", color=INK)
    ax.plot([.08], [.47], marker="o", ms=6, mfc="none", mec=SCREW, mew=1.6)
    ax.text(.16, .47, "a screw driven from the side", fontsize=9, va="center", color=INK)
    ax.text(.04, .30, "Sections from the robot's right:\nforward is to the right.\n\"before\": what would cover these screws.", fontsize=9, va="center", color=MUTED)
    fig.suptitle("Torso v9: the order it goes together in, and how each screw is reached", fontsize=14, color=INK, x=0.012, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.975), h_pad=3.0, w_pad=1.0)
    out = os.path.join(os.path.dirname(OUT), "torso_v9_order.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, facecolor="white")
    print(os.path.relpath(out, paths.ROOT))
    return out


def main():
    order()
    fig, axes = plt.subplots(1, 3, figsize=(16.0, 6.9), dpi=150, gridspec_kw=dict(width_ratios=(196, 196, 144)))
    front(axes[0])
    rear(axes[1])
    section(axes[2])
    fig.tight_layout(w_pad=2.0)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    fig.savefig(OUT, facecolor="white")
    print(os.path.relpath(OUT, paths.ROOT))
    return OUT


if __name__ == "__main__":
    main()
