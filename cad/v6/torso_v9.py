"""torso_v9: the torso between the hip-yaw bearing housing and the shoulder girdle.

Two bays either side of one bulkhead, the pack low behind the yaw servos:

  pelvis_v9        both yaw cells under one ceiling, the servos' cases FORWARD of
                   their axes (turned half round from v5-v8). Printed ceiling down.
  tray_v9          the pack's floor, front wall and sides, aft of the pelvis.
                   Printed floor down.
  frame_v9         the bulkhead and the front bay's sides, on the pelvis's
                   ceiling. Printed as it stands.
  roof_v9          the deck: the shoulder girdle screws to it. Printed top down.
  switch_panel_v9  the deck's aft strip: main switch, activation button, E-stop,
                   all levers up, and the rear door's insert. Printed top down.
  rear_door_v9     the rear bay's one door: a hook behind the tray's curb, one M3
                   thumbscrew at the top. Printed aft face down.
  front_cover_v9   the front bay's cover, two screws into the frame, two into the pelvis: it ties
                   the frame's front end to the pelvis. Printed front face down.
  bms_carrier_v9   power lite's size and hole pattern; power lite on its aft
                   face, the protection board on its forward face. Printed
                   forward face down.
  bms_holder_v9    the protection board's frame, lips over its bare edge spans.
                   Printed forward face down.
  sd_door_v9, usb_door_v9   doors in the front bay's sides: a lip at the aft end, one screw.

None of them needs supports. The pelvis, the tray and the frame screw together:
torso_screws_v9 lists every screw and checks its length against these solids.

Frame: dimensions_v6's pelvis frame (forward +x, the robot's left +y, z = 0 the plane of
v5-v8's deck top); this torso's deck top is at z = V.TORSO_TOP_Z.

BOARD ORIENTATION (the figure: docs/img/torso_v9_boards.png)
  Pi 4B            stands on the bulkhead's forward face, parts FORWARD, 40-pin
                   header UP. USB/Ethernet end at +y (left), microSD at -y
                   (right), USB-C / HDMI / camera / audio edge DOWN.
  General Driver   on the Pi's header, parts FORWARD. Its tab with the spare
                   40-pin socket stands 8.99 above the Pi's header edge, the
                   socket's mouth AFT. Service edge (H1 power in, both USB-C) at
                   +y; bus edge (H5, H6, SW1) DOWN.
  power lite       stands aft of the bulkhead, parts AFT (toward the rear door),
                   J3 / J11 / J12 edge UP, servo plugs J4-J8 at +y, the pack's
                   XT60 (J1) and balance plug (J2) at -y.
  protection board on the carrier's forward face, back to back with power lite:
                   bare face on the carrier, parts FORWARD, 60 across, 34 tall.

    .venv/bin/python cad/v6/torso_v9.py           # checks; the parts' table
    .venv/bin/python cad/v6/torso_v9.py --step    # + build/v6/step/torso_assembly_v9.step
    .venv/bin/python cad/v6/torso_v9.py --figures # + docs/img/torso_v9_boards.png
"""
from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..")]

os.environ.setdefault("MUJOCO_GL", "cgl" if sys.platform == "darwin" else "egl")

from build123d import Color, Compound, Cone, Plane, Polygon, Pos, Rot, Text, export_step, extrude  # noqa: E402
from common import dimensions as D  # noqa: E402
import dimensions_v6 as V  # noqa: E402
from common import shapes as P  # noqa: E402
import paths  # noqa: E402

box, cyl_x, cyl_y, cyl_z = P.box, P.cyl_x, P.cyl_y, P.cyl_z
wedge_x, wedge_y = P.wedge_x, P.wedge_y
csk_x, csk_z = P.csk_x, P.csk_z

OUT_STEP = os.path.join(paths.BUILD, "v6", "step")

PIECES = ("pelvis_v9", "tray_v9", "frame_v9", "roof_v9", "switch_panel_v9", "rear_door_v9", "front_cover_v9",
          "bms_carrier_v9", "bms_holder_v9", "sd_door_v9", "usb_door_v9")
# rows = print axes in model coords (check_printability's convention)
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
RX180 = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))
RY_XUP = ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
RY_XDOWN = ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
RX_YDOWN = ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
RX_YUP = ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
PRINT_ORIENT = {
    "pelvis_v9": RX180,          # ceiling on the bed, the cells open upward
    "tray_v9": IDENT,            # floor on the bed
    "frame_v9": IDENT,           # as it stands: its feet on the bed
    "roof_v9": RX180,            # deck top on the bed, the rails rise
    "roof_v9_armless": RX180,
    "switch_panel_v9": RX180,    # top on the bed, the door's boss rises
    "rear_door_v9": RY_XUP,      # aft face (-x) on the bed, sides and lip rise
    "front_cover_v9": RY_XDOWN,  # front face (+x) on the bed
    "bms_carrier_v9": RY_XDOWN,  # forward face on the bed, power lite's spacers rise
    "bms_holder_v9": RY_XDOWN,   # forward face (the lips) on the bed
    "sd_door_v9": RX_YUP,        # outer face (-y) on the bed
    "usb_door_v9": RX_YDOWN,     # outer face (+y) on the bed
}

W = D.WALL
WPORT_Y, WPORT_Z = (49.6, 56.8), -34.5            # the leg leads' port, beside the pack's +y end: tray wall and bulkhead
RAIL_IN = 1.0                                  # the roof's rails, into the frame's sides
HY, YI = V.HOUSING_HW, V.HOUSING_HW - W        # outer and inner half width
PHW = V.PELVIS_HW
HIPS = (V.HIP_SEP / 2, -V.HIP_SEP / 2)
ZB, ZC = V.YAW_BOX_BOT_Z, V.CELL_TOP_Z         # underside (on the bearing housing); the front bay's floor
TOP = V.TORSO_TOP_Z                            # the deck's top
CLR = D.CASE_SCREW_CLEAR
# The M2.5 heat-set insert on hand (Hanglife HLTI-M2.5-001, its bag's label,
# 2026-12-16): M2.5 x OD 3.5 x L 4.0, hole 3.16-3.2, at least 5.0 deep, wall >= 1.6
# They hold the circuit boards only (the Pi's standoffs, power lite's carrier); the rear door's
# thumbscrew has the M3 one. Every other screw is the robot's M2.5 x 8 flat-head self-tapper, its
# head in a countersink, its thread in a PILOT_D hole in the printed part behind.
INS_D, INS_DEPTH = 3.2, 5.5
INS_R = INS_D / 2 + 1.7
PILOT_D, PILOT_DEPTH = D.CASE_SCREW_PILOT, 6.3  # an x 8 through a 2.6 plate reaches 5.9 with the smallest head
YAW_SEAT_CLR = 0.3                             # the yaw servo's proud idler-side features vs the ceiling

# --- plan (x) ----------------------------------------------------------------
PEL_X = (-D.YAW_BOX_X_FRONT, -D.YAW_BOX_X_REAR)   # -13.01..+38.01 the turned cells
BK = (PEL_X[0], PEL_X[0] + W)                  # the bulkhead: the cells' aft wall, carried up
PI_X0 = BK[1] + V.PI_OFF_BULKHEAD                  # the Pi's solder face
PI_X1 = PI_X0 + V.PI_PCB_T
GD_X0 = PI_X1 + V.HAT_GAP
GD_X1 = GD_X0 + D.BR_PCB_T
XF = max(GD_X1 + V.GD_CLEAR, PEL_X[1] + 0.3)   # the front cover's inner face
CAR = (BK[0] - V.PCM_GAP - W, BK[0] - V.PCM_GAP)   # the carrier's plate
XP = CAR[0] - V.PWRB_SOLDER_GAP - V.PWRB_T     # power lite's parts face
SWX = -48.0                                    # the switches' line: their nuts clear the girdle's aft edge
XA = min(XP - V.PWRB_COMP - V.PWRB_COMP_AIR, SWX - 10.8)   # the rear door's inner face
TW = (BK[0] - W, BK[0])                        # the tray's front wall, on the pelvis's aft face
PACK_X = (TW[0] - V.STRAP_GAP - V.BATT[2], TW[0] - V.STRAP_GAP)   # the pack, on edge
DS = XP + 1.0                                  # the frame's sides stop here: the pack's plug pulls off sideways behind them
PAN_X = (XA + 0.3, SWX + 9.1)                  # the switch panel
ROOF_X0 = SWX + 9.4
# --- heights (z) -------------------------------------------------------------
PF = ZB + V.PACK_FLOOR                         # the pack stands on ribs at this height
PTOP = PF + V.BATT[1]
PLB = PTOP + V.PWRB_OVER_PACK                  # power lite's lower edge
PORT_Z = ZC + 9.5                              # the stack's lowest point: the Pi's port edge jacks, over the yaw plugs
PI_Z0 = PORT_Z + 2.5                           # the Pi's lower (port) edge
PI_Z1 = PI_Z0 + V.PI_OUTLINE[1]                # its header edge
TAB_Z1 = PI_Z1 + V.GD_TAB[0]                   # the General Driver's tab's top
TS = ZB + 51.7                                 # the tray's sides' top, aft
LAP = ZB + 45.0                                # its front wall's top
GZ = TOP - W - (DS - XA) - 6.6                      # where the frame's 45 deg gussets leave its aft edge
FCZ = (ZC + TOP - W) / 2                             # the front cover's two screws: the middle of its side edges
# --- across (y) --------------------------------------------------------------
PI_Y0 = -48.0                                  # the Pi's microSD end
PL_Y0 = -40.0                                  # power lite's J1 end (its board x = 0)
SWY = {"main": -21.4, "button": 12.6, "estop": 43.4}
BMS_Y = (-V.PCM_L / 2, V.PCM_L / 2)
BMS_Z = (PLB + 32.2 - V.PCM_W / 2, PLB + 32.2 + V.PCM_W / 2)
HOLD_RIM, HOLD_T, HOLD_LIP = 3.5, 2.5, 1.2     # the holder: its rim round the board, its plate over it, its lips' reach
CURB_T, CURB_H, CURB_HW, HOOK_T = 3.0, 5.5, 40.0, 5.0   # the tray's curb at the rear door: thickness, height, half width; the door's hook
DOOR_T = 2.0                                   # the side doors' plate
WIN_PEAK_OVER, WIN_PEAK = 20.0, 8.0            # a side window wider than this: its top corners cut by this much
DOOR_RIB_OVER, DOOR_RIB_W, DOOR_RIB_H = 40.0, 1.6, 2.4   # a door longer than this gets two ribs inside: width, height
DOOR_EAR, DOOR_EAR_D = 8.0, 6.3                # their screw ear in the frame: its side, its depth into the bay
HOLD_CHAMFER = 3.0                             # its outer corners, cut at 45 deg
HOLD_EAR_W = 9.0                               # its screw ears' width
MARK_D, MARK_W = 0.4, 0.6                      # the carrier's engraved marks: depth (two layers), line width
HOLD_EAR = 5.7                                 # its two M2 screws: above and below the board
# --- screws ------------------------------------------------------------------
FOOT_T = 3.2                                   # the frame's feet
KY, KZ, KB = 0.0, TOP - W - 6.6, 4.2                # the rear door's M3 thumbscrew, centred; its boss's half width
KD, KL = D.HEATSET_D, 7.0                      # its insert: the M3 x D4.6 one (4-6 long), 4.1 pilot
# Screws into bosses on the frame's sides stand at SIDE_Y, and their bosses reach no further in than
# a driver needs to pass: straight down beside them onto the yaw servos' outer front screws (a slim
# one), and from aft under the switch panel's onto power lite's upper +y corner (D.ACCESS_D).
SIDE_Y, SIDE_WALL, DRIVER_AIR = 57.5, 1.4, 0.3
SIDE_Y0 = SIDE_Y - PILOT_D / 2 - SIDE_WALL     # the bosses' inner edge
FC_Y = SIDE_Y                                  # the front cover's two side screws
ROOF_S = [(-6.5, 49.0), (-6.5, -49.0), (33.0, SIDE_Y), (33.0, -SIDE_Y)]
PAN_S = [(SWX + 0.8, SIDE_Y), (SWX + 0.8, -SIDE_Y)]
PEL_S = [(-5.6, 21.0), (-5.6, -21.0)]          # frame onto the pelvis, from above
COV_P = [(21.0, ZC - 6.0), (-21.0, ZC - 6.0)]  # the front cover's lower edge onto the pelvis's front wall: it holds the frame's front end down
TRAY_P = [(s * 21.0, z) for s in (1, -1) for z in (ZB + 27.0, ZB + 10.0)]   # tray to pelvis
TRAY_F = [(s * 36.0, ZC + 4.5) for s in (1, -1)]                            # tray to bulkhead
STRAP_Z = (ZB + 10.0, ZB + 22.0)               # two slots in the tray's front wall, STRAP_SLOT tall; the bar between them
STRAP_SLOT, STRAP_HW = 4.0, 11.5               # a 20 mm strap
# x0, x1, z0, z1. Each window reaches DOOR_EAR below what it gives access to: the door's screw ear stands there
SD_WIN = (PI_X0 - 6.0, PI_X0 + 7.0, PI_Z0 + 13.0, PI_Z0 + 39.0)   # in the -y side: the microSD card
USB_WIN = (PI_X0 + 2.0, XF - 8.2, PI_Z0 - 6.0, PI_Z0 + 58.0)      # in the +y side: the Pi's USB end, the General Driver's USB-C

assert abs(TOP - (PLB + V.PWRB_OUTLINE[1] + V.PWRB_UNDER_ROOF)) < 1e-6, "dimensions_v6: the deck is not where power lite puts it"
assert TAB_Z1 + 3.0 <= TOP - V.NECK_WELL_D - 2.0, "the General Driver's tab is under the neck floor"
assert XF + W - (XA - W) <= D.BED and 2 * HY <= D.BED


def union(parts):
    out = None
    for p in parts:
        out = p if out is None else out + p
    return out


# ============================================================================
# the stand-ins: boards, pack, switches, plugs
# ============================================================================
def _pi(u0, u1, v0, v1, h):
    """A part on the Pi: u from its microSD end, v up from its port edge, h off its parts face."""
    return box(PI_X1, PI_X1 + h, PI_Y0 + u0, PI_Y0 + u1, PI_Z0 + v0, PI_Z0 + v1)


def mock_pi4():
    m = box(PI_X0, PI_X1, PI_Y0, PI_Y0 + V.PI_OUTLINE[0], PI_Z0, PI_Z1)
    m += _pi(7, 58, 50, 55, 8.5)                                       # the 40-pin header
    m += _pi(66.7, 88, 37.7, 53.8, 13.5) + _pi(70.5, 88, 20.5, 33.6, 16) + _pi(70.3, 88, 2.4, 15.6, 16)   # Ethernet, USB
    m += _pi(6.9, 15.5, -1.2, 6, 3.2) + _pi(22.8, 29.2, -1.4, 6.5, 3) + _pi(36.4, 42.6, -1.4, 6.5, 3)     # USB-C, HDMI x 2
    m += _pi(45, 49, 0.4, 22.5, 5.5) + _pi(50.5, 57.5, -2.5, 12.5, 6)  # camera, audio
    m += box(PI_X0 - 1.5, PI_X0, PI_Y0 - 2.5, PI_Y0 + 13, PI_Z0 + 22, PI_Z0 + 34)   # the microSD card
    return m


GD_Y = (PI_Y0, PI_Y0 + D.BOARD_GD_OUTLINE[0])           # its ESP32 end .. its service edge
GD_Z = (PI_Z1 - D.BOARD_GD_OUTLINE[1], PI_Z1)           # its bus edge .. the Pi's header edge
TAB_Y = (PI_Y0 + V.GD_TAB_IN, PI_Y0 + V.GD_TAB_IN + V.GD_TAB[1])
SOCK_H = 8.5                                            # a 2x20 socket


def mock_gd():
    m = box(GD_X0, GD_X1, *GD_Y, *GD_Z) + box(GD_X0, GD_X1, *TAB_Y, PI_Z1 - 1, TAB_Z1)
    m += box(GD_X0 - SOCK_H, GD_X0, TAB_Y[0] + 1, TAB_Y[1] - 1, PI_Z1 + 3.2, PI_Z1 + 8.2)     # the spare socket, its mouth aft
    m += box(PI_X1 + 8.5, GD_X0, TAB_Y[0] + 1, TAB_Y[1] - 1, PI_Z1 - 6, PI_Z1 - 1)            # its socket on the Pi's header
    for (u0, u1), h, pr in ((D.BOARD_GD_U_INLET, 6, 0.5), (D.BOARD_GD_U_USB, 3.2, .91), (D.BOARD_GD_U_LIDAR, 3.2, .91)):
        m += box(GD_X1, GD_X1 + h, GD_Y[1] - 8, GD_Y[1] + pr, GD_Z[0] + u0, GD_Z[0] + u1)     # H1, USB-C x 2
    m += box(GD_X1, GD_X1 + 3.5, GD_Y[1] - 20, GD_Y[1] - 8, GD_Z[0] + .5, GD_Z[0] + 8)        # SW1
    for u0 in (1.5, 13.5):                                                                    # H5, H6
        m += box(GD_X1, GD_X1 + 7.5, GD_Y[1] - 27.5, GD_Y[1] - 22.5, GD_Z[0] + u0, GD_Z[0] + u0 + 10.5)
    m += box(GD_X1, GD_X1 + 3.3, GD_Y[0] + .5, GD_Y[0] + 20, GD_Z[1] - 26, GD_Z[1] - 8)       # the ESP32
    return m


PI_HOLES_Y = (PI_Y0 + V.PI_HOLE_INSET, PI_Y0 + V.PI_HOLE_INSET + V.PI_HOLES[0])
PI_HOLES_Z = (PI_Z0 + V.PI_HOLE_INSET, PI_Z0 + V.PI_HOLE_INSET + V.PI_HOLES[1])


def mock_stack_standoffs():
    return union([cyl_x(2.5, PI_X1, GD_X0, y, z) for y in PI_HOLES_Y for z in PI_HOLES_Z])


def pl_yz(bx, by):
    """Power lite's board coordinates (dimensions_v6 PWRB_PARTS: origin at J1's top corner seen from its
    parts side as drawn) -> (y, z) here: turned half round, J3's edge up."""
    return PL_Y0 + bx, PLB + by


PL_HOLES = [pl_yz(bx, by) for bx in (V.PWRB_HOLE_INSET, V.PWRB_OUTLINE[0] - V.PWRB_HOLE_INSET)
            for by in (V.PWRB_HOLE_INSET, V.PWRB_OUTLINE[1] - V.PWRB_HOLE_INSET)]


# the switch panel's bosses' underside at their inner edge: a D.ACCESS_D driver on power lite's upper +y screw passes under it
PAN_BOSS_Z = max(z for _, z in PL_HOLES) + (D.ACCESS_D / 2 + DRIVER_AIR) * math.sqrt(2) - (SIDE_Y0 - max(y for y, _ in PL_HOLES))
assert TOP - W - PAN_BOSS_Z >= 2.0, "the switch panel's boss is a sliver at its inner edge"
assert SIDE_Y0 >= max(HIPS) + D.CASE_HOLE_LAT + 2.5 + DRIVER_AIR, "a slim driver does not pass the side bosses onto the yaw servos' screws"


def mock_pwrb():
    m = box(XP, XP + V.PWRB_T, PL_Y0, PL_Y0 + V.PWRB_OUTLINE[0], PLB, PLB + V.PWRB_OUTLINE[1])
    for ref, bx0, bx1, by0, by1, h in V.PWRB_PARTS:
        (ya, za), (yb, zb) = pl_yz(bx0, by0), pl_yz(bx1, by1)
        m += box(XP - (h if ref != "J4-J8" else 8.5), XP, ya, yb, za, zb)
    return m


def mock_bms():
    """Bare face on the carrier, parts forward; its parts' envelope stops BMS_BARE_IN short of its edges,
    where the holder's lips are (they sit on the bare spans only)."""
    x, i = CAR[1], V.PCM_BARE_IN
    return box(x, x + V.PCM_PCB_T, *BMS_Y, *BMS_Z) + \
        box(x + V.PCM_PCB_T, x + V.PCM_H, BMS_Y[0] + i, BMS_Y[1] - i, BMS_Z[0] + i, BMS_Z[1] - i)


def mock_pack():
    return box(*PACK_X, -V.BATT_HY, V.BATT_HY, PF, PTOP)


def _rod(a, b, r):
    """A round rod of radius r from point a to point b."""
    from build123d import Align, Cylinder, Location, Plane
    d = [v - u for u, v in zip(a, b)]
    n = math.sqrt(sum(v * v for v in d))
    c = Cylinder(r, n, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return c.moved(Location(Plane(origin=a, z_dir=tuple(v / n for v in d))))


SEAT = TOP - W                                 # the panel's underside: the switches' bodies seat on it


def mock_main(lever=0.0):
    """The main switch (dimensions_v6 SW_*), its lever throwing across the robot, a spade
    connector SW_SPADE long on each terminal."""
    x, y, z = SWX, SWY["main"], SEAT
    m = box(x - 7.75, x + 7.75, y - 15, y + 15, z - V.SW_BODY[2], z)
    for s in (1, -1):
        m += box(x - 4, x + 4, y + s * 8 - 3, y + s * 8 + 3, z - V.SW_BODY[2] - V.SW_TERM_L - V.SW_SPADE, z - V.SW_BODY[2] + .1)
    m += cyl_z(V.SW_BUSH_D / 2 - .05, z, z + V.SW_THREAD_L, x, y) + cyl_z(8.2, z + 3, z + 5.4, x, y)
    t = math.radians(lever)
    return m + _rod((x, y, z + 8.5), (x, y + V.SW_LEVER_L * math.sin(t), z + V.SW_THREAD_L + V.SW_LEVER_L * math.cos(t)), V.SW_LEVER_D / 2)


def mock_estop(lever=V.ES_THROW_DEG):
    """The E-stop toggle (dimensions_v6 ES_*). Lever OUT (+y, the robot's left) is RUN; pushed IN is STOP."""
    x, y, z = SWX, SWY["estop"], SEAT
    m = box(x - 3.43, x + 3.43, y - 6.35, y + 6.35, z - V.ES_BODY[2], z) + \
        box(x - 1, x + 1, y - 5.5, y + 5.5, z - V.ES_BODY[2] - V.ES_LUG_L, z - V.ES_BODY[2])
    m += cyl_z(3.1, z, z + V.ES_BUSH_L, x, y) + cyl_z(4.6, z + 3, z + 5.9, x, y)
    t = math.radians(lever)
    return m + _rod((x, y, z + 8.4), (x, y + V.ES_TIP * math.sin(t), z + V.ES_TIP * math.cos(t)), V.ES_LEVER_D / 2)


def mock_button():
    """The protection board's activation button (RadioShack 275-1549)."""
    x, y, z = SWX, SWY["button"], SEAT
    m = box(x - 5, x + 5, y - 7, y + 7, z - 13, z) + box(x - 3, x + 3, y - 6, y + 6, z - 20.5, z - 13)
    return m + cyl_z(3, z, z + 10, x, y) + cyl_z(1.35, z + 9, z + 12, x, y) + cyl_z(4.35, z + 11.8, z + 19.8, x, y)


def mock_switches():
    return mock_main() + mock_estop() + mock_button()


def fingers():
    """A fingertip V.ES_FINGER wide against each side of each thrown lever, from above."""
    out = {}
    for n, tipl, a, rr in (("main", V.SW_THREAD_L + V.SW_LEVER_L, V.SW_THROW_DEG, V.SW_LEVER_D / 2),
                           ("estop", V.ES_TIP, V.ES_THROW_DEG, V.ES_LEVER_D / 2)):
        for s in (1, -1):
            tip = SWY[n] + s * (tipl * math.sin(math.radians(a)) + rr)
            ya, yb = sorted((tip, tip + s * V.ES_FINGER))
            out[f"finger_{n}_{'+' if s > 0 else '-'}y"] = box(SWX - 6, SWX + 6, ya, yb, SEAT + tipl * math.cos(math.radians(a)) - 8, SEAT + 52)
    return out


def mock_door_screw():
    """A knurled M3 x 8 thumbscrew: 12 across, 8 tall, NOMINAL; measure the one fitted."""
    return cyl_x(6.0, XA - W - 8.0, XA - W, KY, KZ) + cyl_x(1.5, XA - W - .1, XA - W + V.REAR_DOOR_SCREW_L, KY, KZ)


def mock_yaw_servos():
    """Each hip-yaw servo's case in its cell, turned: its cable end forward."""
    return union([box(-D.YAW_CASE_X_FRONT, -D.YAW_CASE_X_REAR, by - D.SV_WID / 2, by + D.SV_WID / 2, ZB + .5, ZC - W - .05)
                  for by in HIPS])


def mock_plugs():
    """Everything that plugs in, with its housing and the turn of its wires."""
    out = {}
    zi = GD_Z[0] + sum(D.BOARD_GD_U_INLET) / 2
    out["plug_H1"] = box(GD_X1, GD_X1 + 6, GD_Y[1] + .6, GD_Y[1] + 18, zi - 4, zi + 4)
    out["plug_H5"] = box(GD_X1 + 7.6, GD_X1 + 17.5, GD_Y[1] - 28, GD_Y[1] - 22, GD_Z[0] + 1, GD_Z[0] + 12.5)
    out["plug_spare40"] = box(BK[1] + .5, GD_X0 - SOCK_H - .1, *TAB_Y, PI_Z1 + 2.5, PI_Z1 + 9)
    out["plug_audio"] = cyl_z(4.5, PI_Z0 - 34, PI_Z0 - 2.7, PI_X1 + 3, PI_Y0 + 54)
    y, z = pl_yz(0, 15.4)
    out["plug_XT60"] = box(XP - 8.4, XP, y - 17, y - .3, z - 8, z + 8)
    (ya, za), (yb, zb) = pl_yz(1.65, 33.55), pl_yz(7.4, 45.95)
    out["plug_balance"] = box(XP - 22, XP - 10, ya, yb, za, zb)
    for k in range(5):
        y, z = pl_yz(89.8, 1.55 + 10.8 * k + 5.4)
        out[f"plug_J{4 + k}"] = box(XP - 17, XP - 8.6, y - 4.9, y, z - 4.2, z + 4.2)
    for s, by in zip("LR", HIPS):                                      # the yaw servos' two ports each, up through the ceiling
        out["plug_yaw_" + s] = box(D.SV_CONN_L[0], D.SV_CONN_L[1], by - 10, by + 10, ZC - W, ZC - W + 9)
    return out


# ============================================================================
# the pelvis
# ============================================================================
def _cells():
    """Both yaw cells under one ceiling: v5-v8's cell (plan, depth, seat gap, mouth lead-ins,
    stator screws), drawn cable end aft as there, then turned half round its axis."""
    x0, x1 = D.YAW_BOX_X_REAR, D.YAW_BOX_X_FRONT
    cx0, cx1 = D.YAW_CASE_X_REAR - D.YAW_SEAT_GAP, D.YAW_CASE_X_FRONT + D.YAW_SEAT_GAP
    cyw, wt, lead, zcb = D.YAW_BOX_HW_IN, D.YAW_SEAT_WALL, D.YAW_BOX_LEADIN, ZC - W
    p = box(x0, x1, -PHW, PHW, ZB, ZC)
    for by in HIPS:
        p -= box(cx0, cx1, by - cyw, by + cyw, ZB - 1, zcb)
        p -= wedge_y([(cx0, ZB), (cx0, ZB + lead), (cx0 - lead, ZB)], by - cyw - wt - 1, by + cyw + wt + 1)
        p -= wedge_y([(cx1, ZB), (cx1, ZB + lead), (cx1 + lead, ZB)], by - cyw - wt - 1, by + cyw + wt + 1)
        for s in (1, -1):
            yi = by + s * cyw
            p -= wedge_x([(yi, ZB), (yi, ZB + lead), (yi + s * lead, ZB)], cx0 - wt - 1, cx1 + wt + 1)
    p -= box(cx0, cx1, -V.HOUSING_CHAN_HW, V.HOUSING_CHAN_HW, ZB - 1, zcb)      # the centre channel
    for by in HIPS:
        # stator screws: 4 x M2.5 x 5 flat heads down through the ceiling into the idler-side case rows
        for xrow in D.YAW_CASE_HOLES_IDLER:
            for s in (1, -1):
                p -= cyl_z(CLR / 2, zcb - 1, ZC + 1, -xrow, by + s * D.CASE_HOLE_LAT)
                p -= csk_z(-xrow, by + s * D.CASE_HOLE_LAT, ZC, +1)
        # the case's idler face seats flat on the ceiling: a hole for its free-hub post, a window for
        # the moulded back-cover platform (a skin kept round the two stator countersinks beside it)
        p -= cyl_z(D.SV_IDLER_HUB_HW + YAW_SEAT_CLR, zcb - 1, ZC + 1, 0, by)
        px0, px1 = D.SV_IDLER_BOSS_Z[0] - YAW_SEAT_CLR, D.SV_IDLER_BOSS_Z[1] + YAW_SEAT_CLR
        py0, py1 = by - D.SV_IDLER_BOSS_HW - YAW_SEAT_CLR, by + D.SV_IDLER_BOSS_HW + YAW_SEAT_CLR
        p -= box(px0, px1, py0, py1, zcb - 1, zcb + (D.SV_IDLER_CASE_FACE - D.SV_IDLER_BOSS_Y) + YAW_SEAT_CLR)
        keep = union([cyl_z(D.CASE_CS_D / 2 + 1.0, zcb - 1, ZC + 1, -max(D.YAW_CASE_HOLES_IDLER), by + s * D.CASE_HOLE_LAT)
                      for s in (1, -1)])
        p -= box(px0, px1, py0, py1, zcb - 1, ZC + 1) - keep
    for s in (1, -1):                                                  # two webs under the middle of the ceiling: it bridges 16, not 50
        p += box(cx0 - .1, cx1 + .1, s * 8.5 - 1.2, s * 8.5 + 1.2, zcb - 14, zcb + .1)
    for by in HIPS:                                                    # both ports of each servo, whole: the plugs go in from above
        p -= box(-D.SV_CONN_L[0] + 0.5, -10.0, by - 4.5, by + 4.5, zcb - 1, ZC + 1)
        p -= box(-D.SV_CONN_L[1] - 0.25, -D.SV_CONN_L[0] + 0.25, by - 11.2, by + 11.2, zcb - 1, ZC + 1)
        p -= box(-12.0, -8.0, by - 6.0, by + 6.0, zcb - 1, ZC + 1)
    return Rot(0, 0, 180) * p


def pelvis_v9():
    x0, x1 = PEL_X
    p = _cells()
    p += box(x0, x1, -HY, HY, ZC - W, ZC) - box(x0 + 1, x1 - 1, -PHW + 1, PHW - 1, ZC - W - 1, ZC + 1)   # its ceiling, out to the frame's sides
    p -= box(-9.5, 11.0, -7.2, 10.8, ZC - 20, ZC + 1)                  # the Pi's audio plug, between the cells
    p -= box(x0 - 1, x0 + 4.5, -STRAP_HW - 1, STRAP_HW + 1, STRAP_Z[0] - 2.5, STRAP_Z[1] + STRAP_SLOT + 2.5)   # the strap turns here, behind the tray's bar
    for x, y in PEL_S:
        p += box(x0 + .5, x + 3.4, y - 3.4, y + 3.4, ZC - 9, ZC - .5)
    for y, z in COV_P:                                                 # the front cover's: the same ribs, in its front wall
        p += box(x1 - 7.4, x1 - .5, y - 3.4, y + 3.4, z - 3.4, ZC - 1)
    for y, z in TRAY_P:                                                # the tray's screws: pilots in its aft wall, ribs up to the ceiling
        p += box(x0 + .5, x0 + 7.4, y - 3.4, y + 3.4, z - 3.4, ZC - 1)
    hx, hy = V.YAW_HOUSING_SCREW_FRONT                                 # the bearing housing's front screw: a fin off the front wall, flared to its boss
    p += box(hx - 4.2, x1 - .5, -10.4, -7.6, ZB, ZC - 1)
    p += wedge_x([(-10.4, ZB), (4.2, ZB), (4.2, ZB + 6.5), (-7.6, ZB + 20.8), (-10.4, ZB + 20.8)], hx - 4.2, hx + 4.2)
    p -= cyl_z(PILOT_D / 2, ZB - 1, ZB + V.YAW_HOUSING_PILOT_DEPTH, hx, hy)
    for x, y in PEL_S:                                                 # the pilots last: the ribs above run through each other's
        p -= cyl_z(PILOT_D / 2, ZC - PILOT_DEPTH, ZC + 1, x, y)
    for y, z in TRAY_P:
        p -= cyl_x(PILOT_D / 2, x0 - 1, x0 + PILOT_DEPTH, y, z)
    for y, z in COV_P:
        p -= cyl_x(PILOT_D / 2, x1 - PILOT_DEPTH, x1 + 1, y, z)
    return p


# ============================================================================
# the battery tray
# ============================================================================
def tray_v9():
    t = box(XA, BK[0], -HY, HY, ZB, ZB + W) + box(*TW, -HY, HY, ZB, LAP)
    for s in (1, -1):
        t += box(XA, BK[0], *sorted((s * YI, s * HY)), ZB, TS)
        for y in (15, 42):                                             # the pack stands on these; the strap runs between the middle two
            t += box(PACK_X[0] - 3, TW[0] + .1, s * y - 1.2, s * y + 1.2, ZB + 1, PF)
    for s in (1, -1):                                                  # the sides' tops drop forward, under the frame's gussets
        t -= wedge_y([(BK[0] + 1, TS - 16.6), (BK[0] + 1, TS + 1), (DS - .6, TS + 1), (DS - .6, TS - .1)],
                     *sorted((s * (YI - .2), s * (HY + 1))))
    for hx, hy in V.YAW_HOUSING_SCREWS:                                # the bearing housing's four aft screws, under the pack
        if hx < 0:
            t += cyl_z(4.2, ZB, PF, hx, hy)
            t -= cyl_z(PILOT_D / 2, ZB - 1, PF + 1, hx, hy)
    for z in STRAP_Z:
        t -= box(TW[0] - 1, TW[1] + 1, -STRAP_HW, STRAP_HW, z, z + STRAP_SLOT)
    for y, z in TRAY_P + TRAY_F:
        t -= cyl_x(CLR / 2, TW[0] - 1, TW[1] + 1, y, z)
        t -= csk_x(y, z, TW[0], -1)
    t += box(XA, XA + CURB_T, -CURB_HW, CURB_HW, ZB, ZB + CURB_H)       # the curb the door's hook sits behind
    t -= box(TW[0] - 1, TW[1] + 1, *WPORT_Y, WPORT_Z, LAP + 1)         # the leg leads' port: a notch in the wall's top
    return t


# ============================================================================
# the frame
# ============================================================================
def frame_v9():
    z0, t = ZC, TOP - W
    c = box(*BK, -HY, HY, z0, t)
    for s in (1, -1):
        a, b = sorted((s * YI, s * HY))
        c += box(BK[0], XF, a, b, z0, t) + box(DS, BK[0] + .1, a, b, TS + .3, t)
        c += wedge_y([(DS + .1, GZ), (DS + .1, t), (XA, t), (XA, t - 6.0)], a, b)
        c += wedge_y([(BK[0] + .1, TS + .4), (BK[0] + .1, TS - 15.5), (DS, TS + .4)], a, b)
    for y, z in PL_HOLES:                                              # the carrier's four screws: inserts aft of the bulkhead
        c += cyl_x(INS_R, CAR[1], BK[0] + .1, y, z)
        c += wedge_y([(BK[0] + .1, z), (BK[0] + .1, z - INS_R - V.PCM_GAP - .3), (CAR[1], z - INS_R), (CAR[1], z)], y - 2.4, y + 2.4)
        c -= cyl_x(INS_D / 2, CAR[1] - 1, CAR[1] + INS_DEPTH, y, z)
    L = PI_X0 - BK[1]
    for y in PI_HOLES_Y:                                               # the Pi's four standoffs, forward
        for z in PI_HOLES_Z:
            c += cyl_x(INS_R, BK[1] - .1, PI_X0, y, z)
            c += wedge_y([(BK[1] - .1, z), (BK[1] - .1, z - INS_R - L - .3), (PI_X0, z - INS_R), (PI_X0, z)], y - 2.4, y + 2.4)
            c -= cyl_x(INS_D / 2, PI_X0 - INS_DEPTH, PI_X0 + 1, y, z)
    for y, z in TRAY_F:
        c += box(BK[1] - .1, BK[0] + 6.8, y - 3.4, y + 3.4, z0, z + 3.4)
        c -= cyl_x(PILOT_D / 2, BK[0] - 1, BK[0] + PILOT_DEPTH, y, z)
    for x, y in PEL_S:                                                 # its feet on the pelvis's ceiling
        c += box(BK[1] - .1, x + 3.4, y - 3.6, y + 3.6, z0, z0 + FOOT_T)
        c -= cyl_z(CLR / 2, z0 - 1, z0 + 5, x, y)
        c -= csk_z(x, y, z0 + FOOT_T, +1)
    for a, e in ((-57, -45), (48, 57)):                                # wire passes beside the carrier ...
        c -= box(BK[0] - 1, BK[1] + 1, a, e, PLB + 8, PLB + 44)
    for y in (-31.0, -6.0, 19.0):                                      # ... and over it, clear of the carrier's bosses
        c -= wedge_x([(y, t - 14), (y + 21.0, t - 14), (y + 21.0, t - 11), (y + 16.0, t - 6), (y + 5.0, t - 6), (y, t - 11)],
                     BK[0] - 1, BK[1] + 1)                              # corners cut: an 11 mm bridge, not 21
    c -= box(BK[0] - 1, BK[1] + 1, *WPORT_Y, WPORT_Z, LAP + 1.5)       # the leg leads' port, beside the pack
    c -= box(BK[0] - 1, BK[1] + 1, -23, 23, TOP - 6.0, TOP)            # the neck floor
    for s in (1, -1):                                                  # the roof's rails
        c -= box(BK[0] - 1, BK[1] + 1, *sorted((s * 53.2, s * 58.65)), TOP - 5.8, TOP)
    for s in (1, -1):                                                  # ... which stand RAIL_IN into the sides' tops: a wall outside the girdle's pilots
        c -= box(-31.4, 9.8, *sorted((s * (YI - .1), s * (YI + RAIL_IN))), TOP - 5.8, t + 1)
    for x, y in ROOF_S + PAN_S:
        s, R = (1 if y > 0 else -1), INS_R
        if x == ROOF_S[0][0]:                                          # off the bulkhead, inside the roof's rails
            c += wedge_y([(BK[1] - .1, t), (x + R, t), (x + R, t - 6.5), (BK[1] - .1, t - 6.6 - 1.2 * (x + R - BK[1]))], y - R, y + R)
        else:
            # under the switch panel the boss's underside leaves a driver's way to power lite's corner screw, 45 deg up from it
            zb = t - PILOT_DEPTH - .2 if (x, y) in ROOF_S else PAN_BOSS_Z
            c += wedge_x([(s * (HY - 1), t), (s * SIDE_Y0, t), (s * SIDE_Y0, zb), (s * (HY - 1), zb - .2 - (HY - 1 - SIDE_Y0))], x - R, x + R)
        c -= cyl_z(PILOT_D / 2, t - PILOT_DEPTH, t + 1, x, y)
    for s in (1, -1):                                                  # the front cover's two screws
        c += wedge_x([(s * (HY - 1), FCZ + 3.6), (s * SIDE_Y0, FCZ + 3.6), (s * SIDE_Y0, FCZ - 3.4), (s * (HY - 1), FCZ - 3.8 - (HY - 1 - SIDE_Y0))], XF - 7.2, XF)
        c -= cyl_x(PILOT_D / 2, XF - PILOT_DEPTH, XF + 1, s * FC_Y, FCZ)
    for (xa, xe, za, zb), s in ((SD_WIN, -1), (USB_WIN, 1)):
        c -= wedge_y(_win_outline((xa, xe, za, zb), 0.0), min(s * 55, s * 65), max(s * 55, s * 65))
        yo, yi = s * (HY - DOOR_T - .25), s * (HY - DOOR_T - .25 - DOOR_EAR_D)
        # the door's screw ear: behind the middle of the window's bottom edge, standing on the sill, steeper than 45 deg under it
        xs, zs = _door_screw((xa, xe, za, zb))
        ear = wedge_x([(yo, za + DOOR_EAR), (yi, za + DOOR_EAR), (yi, za - 1), (s * (HY - W + .6), za - 1 - 1.3 * (DOOR_EAR_D + .25))],
                      xs - DOOR_EAR / 2, xs + DOOR_EAR / 2)
        c += ear & box(-99, 99, -99, 99, ZC, TOP)                      # not below the frame's own foot
        c -= cyl_y(D.CASE_SCREW_PILOT / 2, *sorted((s * (HY + 1), yi - s * .1)), xs, zs)
    return c


def _win_outline(win, inset):
    """A side window's outline, (x, z) points, shrunk by inset: a window wider than WIN_PEAK_OVER has its
    top corners cut at 45 degrees, so the wall over it bridges WIN_PEAK less at each end."""
    x0, x1, z0, z1 = win[0] + inset, win[1] - inset, win[2] + inset, win[3] - inset
    k = WIN_PEAK - 0.4 * inset if win[1] - win[0] > WIN_PEAK_OVER else 0.0
    if not k:
        return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
    return [(x0, z0), (x1, z0), (x1, z1 - k), (x1 - k, z1), (x0 + k, z1), (x0, z1 - k)]


def support_enforcers():
    """Each part's support-enforcer boxes [x0, x1, y0, y1, z0, z1] (print_settings.json), in its model
    frame: the flat top, as printed, of every window through a wall. The supports stand on the
    window's sill and come out through the window; none is in a servo cell."""
    t, m = TOP - W, .2
    u, d = USB_WIN, SD_WIN
    bx = (BK[0] - m, BK[1] + m)
    frame = [(u[0], u[1], HY - W - m, HY + m, u[3] - 10, u[3] + 1),               # the side windows
             (d[0], d[1], -HY - m, -HY + W + m, d[3] - 2, d[3] + 1)]
    frame += [(*bx, a, e, PLB + 42, PLB + 45) for a, e in ((-57, -45), (48, 57))]  # the wire passes beside the carrier
    frame += [(*bx, y, y + 21.0, t - 12, t - 5) for y in (-31.0, -6.0, 19.0)]      # ... and over it
    frame += [(*bx, *WPORT_Y, LAP - .5, LAP + 2.5)]                               # the leg leads' port
    tray = [(TW[0] - m, TW[1] + m, -STRAP_HW, STRAP_HW, z + STRAP_SLOT - 2, z + STRAP_SLOT + 1) for z in STRAP_Z]
    x0 = PEL_X[0]                                                                # the pelvis prints ceiling down: its window's top is its low edge
    pelvis = [(x0 - m, x0 + 4.5, -STRAP_HW - 1, STRAP_HW + 1, STRAP_Z[0] - 3.5, STRAP_Z[0] - .5)]
    return {k: [[round(c, 2) for c in b] for b in v] for k, v in (("frame_v9", frame), ("tray_v9", tray), ("pelvis_v9", pelvis))}


def _door_screw(win):
    """(x, z) of a side door's one screw: the middle of its bottom edge, opposite its lip."""
    return (win[0] + win[1]) / 2, win[2] + DOOR_EAR / 2


# ============================================================================
# the roof, the switch panel
# ============================================================================
def roof_v9(arm_mounts=True):
    """The deck. arm_mounts: the shoulder girdle's pilots (dimensions_v6 GIRDLE_PILOT_XY) in its rails."""
    r = box(ROOF_X0, XF + W, -HY, HY, TOP - W, TOP)
    for s in (1, -1):                                                  # rails under the girdle's screws
        r += box(-31.0, 9.4, *sorted((s * 53.6, s * (YI + RAIL_IN - .25))), TOP - 5.4, TOP - W + .1)
    ax0, ax1 = V.DECK_APER_X
    r -= box(ax0 - .5, ax1 + .5, -23, 23, TOP - 5.5, TOP + 1)          # the neck floor hangs through here
    r -= box(XF - 8, XF - 3, -12, 8, TOP - 5, TOP + 1)                 # the camera's ribbon
    for x, y in ROOF_S:
        r -= cyl_z(CLR / 2, TOP - 5, TOP + 1, x, y)
        r -= csk_z(x, y, TOP, +1)
    if arm_mounts:
        for x, y in V.GIRDLE_PILOT_XY:
            r -= cyl_z(D.M25_TAP / 2, TOP - 4.5, TOP + 1, x, y)
    return r


def switch_panel_v9():
    """A flat plate; the rear door's M3 insert in a boss under its aft edge."""
    p = box(*PAN_X, -HY, HY, TOP - W, TOP)
    for x, y in PAN_S:
        p -= cyl_z(CLR / 2, TOP - 5, TOP + 1, x, y)
        p -= csk_z(x, y, TOP, +1)
    p += box(PAN_X[0], PAN_X[0] + KL + 1.2, KY - KB, KY + KB, KZ - KB, TOP - W + .1)
    p -= cyl_x(KD / 2, XA - 1, PAN_X[0] + KL, KY, KZ)
    for n, d in (("main", V.SW_HOLE_D), ("estop", V.ES_HOLE_D), ("button", V.BTN_HOLE_D)):
        p -= cyl_z(d / 2, TOP - 5, TOP + 1, SWX, SWY[n])
    return p


# ============================================================================
# the doors and the front cover
# ============================================================================
def rear_door_v9():
    t = TOP - W - .3
    d = box(XA - W, XA, -HY, HY, ZB, TOP) + box(XA - W, XA, -43.8, 43.8, TOP - .1, TOP + 12)   # up to the girdle, behind the switches
    for s in (1, -1):                                                  # its sides, between the tray's and the frame's gussets
        a, b = sorted((s * YI, s * HY))
        d += wedge_y([(XA - .1, TS + .3), (DS - .4, TS + .3), (DS - .4, GZ - .9), (XA - .1, t - 6.6)], a, b)
        a, b = sorted((s * (YI - .3), s * (YI - 2.2)))                 # tabs inside the tray's sides
        d += box(XA - .1, XA + 8, a, b, TS - 9, TS + 5) + box(XA - .1, XA + 8, *sorted((s * (YI - 2.2), s * (YI + .1))), TS + .6, TS + 5)
    zf, x0, x1 = ZB + CURB_H + .3, XA + CURB_T + .2, XA + CURB_T + .2 + HOOK_T   # its hook: over the tray's curb and down behind it
    zt = ZB + W + .3                                                   # the hook's face leans 50 deg off the bed as printed: no ledge
    d += wedge_y([(XA - .1, zf), (x0, zf), (x0 + 1.2 * (zf - zt), zt), (x1, zt), (x1, zf + 1.8), (XA - .1, zf + 1.8 + x1 - XA)],
                 -CURB_HW + .4, CURB_HW - .4)
    for k in range(-4, 5):
        d -= box(XA - W - 1, XA + 1, k * 10 - 1.2, k * 10 + 1.2, PLB + 6, PLB + 46)
    return d - cyl_x(D.M3_CLEAR / 2, XA - W - 1, XA + 1, KY, KZ)


def front_cover_v9():
    zb = COV_P[0][1] - 4.6                                             # down over the pelvis's front wall, and on it
    f = box(XF, XF + W, -HY, HY, zb, TOP - W - .2) + box(PEL_X[1], XF + .1, -HY, HY, zb, ZC - .2)
    for y, z in COV_P:
        f -= cyl_x(CLR / 2, PEL_X[1] - 1, XF + W + 1, y, z)
        f -= csk_x(y, z, XF + W, +1)
    for k in range(-4, 5):
        f -= box(XF - 1, XF + W + 1, k * 10 - 1.2, k * 10 + 1.2, PORT_Z + 12, PORT_Z + 54)
    for s in (1, -1):
        f -= cyl_x(CLR / 2, XF - 1, XF + W + 1, s * FC_Y, FCZ)
        f -= csk_x(s * FC_Y, FCZ, XF + W, +1)
        f += box(XF - 3, XF + .1, *sorted((s * (YI - .3), s * (YI - 2.2))), ZC + 1, ZC + 14)
    return f


def _side_door(win, s):
    """A door in a side window: a flush plate, a fixed lip behind the wall at the middle of its top
    edge, and one M2.5 x 8 self-tapping flat head through the middle of its bottom edge into the
    frame's ear. A door longer than DOOR_RIB_OVER gets two ribs along its inner face."""
    x0, x1, z0, z1 = win
    c = 0.3
    a, b = sorted((s * HY, s * (HY - DOOR_T)))
    d = wedge_y(_win_outline(win, c), a, b)
    xc = (x0 + x1) / 2
    hw = min(5.0, (x1 - x0) / 2 - 1.5)
    i0, i1 = sorted((s * (HY - DOOR_T + .1), s * (HY - W - .3)))
    l0, l1 = sorted((s * (HY - W - .25), s * (HY - W - 1.9)))
    d += box(xc - hw, xc + hw, i0, i1, z1 - 3, z1 - c) + box(xc - hw, xc + hw, l0, l1, z1 - 3, z1 + 2)
    if z1 - z0 > DOOR_RIB_OVER:
        r0, r1 = sorted((s * (HY - DOOR_T + .1), s * (HY - DOOR_T - DOOR_RIB_H)))
        for xr in (x0 + c + 1.0, x1 - c - 1.0 - DOOR_RIB_W):
            d += box(xr, xr + DOOR_RIB_W, r0, r1, z0 + DOOR_EAR + 2, z1 - WIN_PEAK - 2)
    xs, zs = _door_screw(win)
    d -= cyl_y(CLR / 2, a - 1, b + 1, xs, zs)
    return d - P.csk_y(xs, zs, s * HY, s)                              # its flat head, flush


def sd_door_v9():
    return _side_door(SD_WIN, -1)


def usb_door_v9():
    return _side_door(USB_WIN, 1)


# ============================================================================
# the protection board's carrier and holder
# ============================================================================
def bms_carrier_v9():
    """Power lite's outline and hole pattern. Aft: spacers V.PWRB_SOLDER_GAP tall that lift power
    lite over its solder joints. Forward: the protection board, back to back with it. One
    M2.5 x 12 pan-head machine screw at each corner goes through power lite, spacer and carrier into the frame's insert."""
    ys, zs = zip(*PL_HOLES)
    i = V.PWRB_HOLE_INSET
    c = box(*CAR, min(ys) - i, max(ys) + i, min(zs) - i, max(zs) + i)
    for y, z in PL_HOLES:
        c += cyl_x(3.4, XP + V.PWRB_T, CAR[0] + .1, y, z)
        c -= cyl_x(CLR / 2, XP, CAR[1] + 1, y, z)
    for z in _holder_screws():                                         # pilots for the holder's M2 self-tappers
        c -= cyl_x(V.M2_TAP / 2, CAR[0] - 1, CAR[1] + 1, 0.0, z)
    return c - _carrier_marks()


def _carrier_marks():
    """Engraved in the carrier's forward face (the face on the bed): the holder's outline, to set
    it down in, and which way the carrier goes in the robot. Read from the front, upright."""
    x1, x0 = CAR[1] + .1, CAR[1] - MARK_D
    (y0, y1), (z0, z1) = BMS_Y, BMS_Z
    g, w, e = HOLD_RIM + .3, MARK_W, HOLD_EAR_W / 2 + .3
    ya, yb, za, zb = y0 - g, y1 + g, z0 - g, z1 + g
    m = box(x0, x1, ya - w, ya, za - w, zb + w) + box(x0, x1, yb, yb + w, za - w, zb + w)
    for z, s in ((za - w, -1), (zb, 1)):                               # the long sides, broken round the screw ears
        m += box(x0, x1, ya, -e - w, z, z + w) + box(x0, x1, e + w, yb, z, z + w)
        zt = _holder_screws()[0 if s < 0 else 1] + s * 3.7
        m += box(x0, x1, -e - w, -e, *sorted((z + (w if s < 0 else 0), zt))) + box(x0, x1, e, e + w, *sorted((z + (w if s < 0 else 0), zt)))
        m += box(x0, x1, -e - w, e + w, *sorted((zt, zt + s * w)))
    face = Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    zc = (z0 + z1) / 2
    for txt, size, y, z in (("PROTECTION BOARD", 4.0, 0.0, zc + 4.0), ("PARTS FACE OUT", 4.0, 0.0, zc - 4.0),
                            ("UP", 6.0, y0 + 9.0, zb + 6.5), ("FRONT", 5.0, y1 - 8.0, zb + 6.5)):
        m += extrude(face * Pos(y, z) * Text(txt, font_size=size), amount=MARK_D + .1)
    m += extrude(face * Pos(y0 - 1.5, zb + 6.5) * Polygon((-3, -2.6), (3, -2.6), (0, 3.2), align=None), amount=MARK_D + .1)
    return m


def _holder_screws():
    return (BMS_Z[0] - HOLD_EAR, BMS_Z[1] + HOLD_EAR)


def bms_yz(px, py):
    """The protection board's photo coordinates (dimensions_v6 PCM_BARE: px along its
    60 mm edge, py along its 34) -> (y, z): seen from the front, as photographed."""
    return BMS_Y[0] + px, BMS_Z[0] + py


def bms_holder_v9():
    """A frame round the protection board on the carrier's forward face: a window the board's
    size, and a lip HOLD_LIP in over its edge wherever that edge is bare (dimensions_v6
    PCM_BARE; its parts come within 0.3 of the edge elsewhere). Two M2 x 6 self-tapping
    flat heads from its own face into the carrier."""
    x0, xt = CAR[1], CAR[1] + V.PCM_PCB_T + 0.1
    x1 = xt + HOLD_T
    (y0, y1), (z0, z1), r = BMS_Y, BMS_Z, HOLD_RIM
    c = box(x0, x1, y0 - r, y1 + r, z0 - r, z1 + r) - box(x0 - 1, x1 + 1, y0 - .3, y1 + .3, z0 - .3, z1 + .3)
    for edge, spans in V.PCM_BARE.items():
        for a0, a1 in spans:
            if edge in ("left", "right"):                              # px 0 / 60: its -y / +y end, spans in py
                ya, yb = (y0 - .4, y0 + HOLD_LIP) if edge == "left" else (y1 - HOLD_LIP, y1 + .4)
                c += box(xt, x1, ya, yb, max(z0 + a0, z0 - .4), min(z0 + a1, z1 + .4))
            else:                                                      # py 0 / 34: its bottom / top edge, spans in px
                za, zb = (z0 - .4, z0 + HOLD_LIP) if edge == "bottom" else (z1 - HOLD_LIP, z1 + .4)
                c += box(xt, x1, y0 + a0, y0 + a1, za, zb)
    for z, s in zip(_holder_screws(), (-1, 1)):
        c += box(x0, x1, -HOLD_EAR_W / 2, HOLD_EAR_W / 2, *sorted((z + s * 3.4, z - s * (HOLD_EAR - r + .1))))
        c -= cyl_x(V.M2_CLEAR / 2, x0 - 1, x1 + 1, 0.0, z)
        c -= Pos(x1 - .5, 0.0, z) * Rot(0, 90, 0) * Cone(V.M2_CLEAR / 2, 2.0, 1.02)   # its flat head, on this side
    face = Plane(origin=(x0 - 1, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    k = HOLD_CHAMFER
    for sy, yc in ((-1, y0 - r), (1, y1 + r)):                         # corners off: clear of the frame's bosses
        for sz, zc in ((-1, z0 - r), (1, z1 + r)):
            c -= extrude(face * Polygon((yc, zc), (yc - sy * k, zc), (yc, zc - sz * k), align=None), amount=x1 - x0 + 2, both=True)
    return c


# ============================================================================
# checks
# ============================================================================
COL = {"pelvis_v9": Color(.35, .55, .90), "tray_v9": Color(.62, .66, .72), "frame_v9": Color(.80, .82, .85),
       "roof_v9": Color(.80, .82, .85), "switch_panel_v9": Color(.85, .2, .2), "rear_door_v9": Color(.95, .60, .25),
       "front_cover_v9": Color(.95, .60, .25), "bms_carrier_v9": Color(.35, .55, .90), "bms_holder_v9": Color(.85, .2, .2),
       "sd_door_v9": Color(.95, .60, .25), "usb_door_v9": Color(.95, .60, .25)}
COL_BOARD, COL_DARK, COL_PLUG = Color(.2, .55, .3), Color(.22, .22, .25), Color(.95, .85, .25)


def parts():
    g = globals()
    return {n: g[n]() for n in PIECES}


def mocks():
    """name -> (solid, colour): the bought parts and the torso's printed neighbours, in this frame."""
    import assembly_v6 as A
    m = {"pi4": (mock_pi4(), COL_BOARD), "general_driver": (mock_gd(), Color(.1, .3, .6)),
         "stack_standoffs": (mock_stack_standoffs(), COL_PLUG), "power_lite": (mock_pwrb(), COL_BOARD),
         "bms": (mock_bms(), Color(.85, .2, .2)), "pack": (mock_pack(), COL_DARK),
         "main_switch": (mock_main(), COL_DARK), "estop": (mock_estop(), Color(.85, .2, .2)), "button": (mock_button(), COL_DARK),
         "door_screw": (mock_door_screw(), COL_PLUG), "yaw_servos": (mock_yaw_servos(), COL_DARK)}
    m.update({k: (v, COL_PLUG) for k, v in mock_plugs().items()})
    g = Color(.80, .82, .85)
    up = Pos(0, 0, TOP)                                                # drawn with the deck they stand on at z = 0
    m["shoulder_girdle_v6"] = (up * A.part_collar(), g)
    m["neck_floor"] = (up * A.part_neck_floor(), g)
    m["yaw_bearing_housing"] = (A.part_bearing_housing(), g)
    return m


def _jst(k):
    """Where the lead leaves the plug in power lite's J(4 + k)."""
    y, z = pl_yz(87.4, 1.55 + 10.8 * k + 5.4)
    return (XP - 18.5, y, z)


LEAD_R = 1.5                                   # a three-wire servo lead, as a rod


def lead_routes():
    """name -> the lead's corners, plug to plug, pelvis frame: the servo branches from power lite's
    J4-J7 to their first servo, the neck's hop on to the right shoulder, and the data lead to the
    General Driver's H5. check() runs a LEAD_R rod along each, but its first and last runs: the
    last run of a shoulder lead is the straight line over the girdle to the pod's notch."""
    xa = XP - 24.3                                                     # aft of power lite's parts, forward of the switches
    yp, zp = sum(WPORT_Y) / 2, WPORT_Z + 3.5                           # through the port beside the pack
    zt = TOP - W - 1.7                                                 # over power lite's top edge, under the deck
    yt = 19.0                                                          # up the deck's aperture beside the neck tube (the girdle is open there)
    xg = (CAR[1] + BK[0]) / 2                                          # between the carrier and the bulkhead
    pod = lambda s: (V.ARM_SHOULDER_X - sum(D.SV_CONN_L) / 2, s * V.GIRDLE_WALL_Y0, TOP + V.ARM_AXIS_Z + D.SV_WID / 2 + W)
    neck = (V.NECK_X - sum(D.SV_CONN_L) / 2, 0.0, TOP - 2.0)
    yaw = lambda s: (sum(D.SV_CONN_L) / 2, s * HIPS[0], ZC - W + 9.0)
    j = [_jst(k) for k in range(5)]
    down = lambda p: [p, (xa, p[1], p[2]), (xa, yp, p[2]), (xa, yp, zp)]
    return {
        "J4 -> R hip yaw": down(j[0]) + [(-4.3, yp, ZC + 7.0), (-4.3, -46.0, ZC + 7.0),   # over the feet's screw heads
                                          (9.0, -46.0, -28.0), yaw(-1)],
        "J6 -> L hip yaw": down(j[2]) + [(-7.0, yp, zp), (-7.0, yp, -28.0), (9.0, 47.0, -28.0), yaw(1)],
        "J5 -> neck": [j[1], (xa, j[1][1], j[1][2]), (xa, 39.5, j[1][2]), (xa, 39.5, 33.0), (-33.0, 39.5, 33.0), (-33.0, 39.5, zt),
                       (xg, 39.5, zt), (xg, 39.5, 41.0), (xg, 2.0, 41.0), neck],
        "neck -> R shoulder": [neck, (xg, -2.0, 41.0), (xg, -yt, 41.0), (xg, -yt, TOP + 12.0), pod(-1)],
        "J7 -> L shoulder": [j[3], (xa, j[3][1], j[3][2]), (xa, 39.5, j[3][2]), (xa, 39.5, 33.0), (-33.0, 39.5, 33.0), (-33.0, 39.5, zt),
                             (xg, 39.5, zt), (xg, yt, zt), (xg, yt, TOP + 12.0), pod(1)],
        "J8 -> H5 (data)": down(j[4]) + [(-7.0, yp, zp), (-7.0, yp, -27.0), (27.0, yp - 4, -27.0), (27.0, -8.0, -27.0), (27.0, -8.0, GD_Z[0] + 1)],
    }


def lead_length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def _lead_rod(a, b):
    return _rod(a, b, LEAD_R)


def vol(a, b):
    try:
        s = a & b
        return 0.0 if s is None else s.volume
    except Exception:  # noqa: BLE001
        return 0.0


def door_off_steps():
    """The rear door coming off: tipped 7 deg out about its foot, lifted until its hook is over the
    tray's curb, then up and aft."""
    d = Pos(XA, 0, ZB + .4) * Rot(0, -7, 0) * Pos(-XA, 0, -ZB - .4) * rear_door_v9()
    up = [Pos(0, 0, i) * d for i in (0, 1, 2, 3, 4)]
    return up + [Pos(-i, 0, 4 + i) * d for i in range(1, 9)]


def pack_out_steps():
    """The pack lifted off its ribs and drawn straight aft."""
    p = mock_pack()
    return [Pos(-6 * i, 0, .5) * p for i in range(0, 15)]


BODY = ["pelvis_v9", "tray_v9", "frame_v9"]
# what comes out, the step it moves by, how many steps, what is in place
PATHS = {
    "strap through both slots, round the bar": (["strap_turn"], (0, 0, 0), 1, BODY + ["yaw_servos", "plug_audio"]),
    "rear door: top out, then up and off": (["door_tilted"], (-1, 0, 1), 8, BODY + ["roof_v9", "switch_panel_v9", "power_lite", "pack", "main_switch", "plug_XT60"]),
    "pack out the back, strap undone": (["pack_up"], (-6, 0, 0), 14, BODY + ["yaw_bearing_housing", "power_lite", "plug_XT60", "bms_carrier_v9"]),
    "pack plug off sideways": (["plug_XT60"], (0, -3, 0), 10, BODY + ["power_lite"]),
    "switch panel out the back": (["switch_panel_v9", "main_switch", "estop", "button"], (-4, 0, 0), 12, BODY + ["roof_v9", "power_lite", "shoulder_girdle_v6"]),
    "pack out first; power lite and the carrier back 4, down 10": (["boards_back"], (0, 0, -2), 6, BODY + ["roof_v9"]),
    "then out the back": (["boards_low"], (-4, 0, 0), 18, BODY + ["roof_v9"]),
    "Pi stack out the front": (["pi4", "general_driver", "stack_standoffs"], (5, 0, 0), 14, BODY + ["roof_v9", "neck_floor", "plug_yaw_R", "plug_yaw_L"]),
    "roof up": (["roof_v9"], (0, 0, 5), 10, BODY + ["power_lite", "general_driver", "pi4"]),
    "frame up off the pelvis": (["frame_v9"], (0, 0, 5), 6, ["pelvis_v9", "tray_v9"]),
    "yaw servos in from below": (["yaw_servos"], (0, 0, -6), 8, ["pelvis_v9", "tray_v9"]),
    "yaw plugs up, stack out": (["plug_yaw_R", "plug_yaw_L"], (0, 0, 4), 10, BODY),
}


def check(verbose=True):
    """Every part one solid; nothing overlaps; every removal path clear; a finger each side of each lever."""
    say = print if verbose else (lambda *a, **k: None)
    S = parts()
    M = {n: s for n, (s, _) in mocks().items()}
    A = {**S, **M}
    bad = tot = 0
    say(f"deck top {V.GIRDLE_Z:.2f} over the ground; torso x {XA - W:.2f}..{XF + W:.2f} ({XF - XA + 2 * W:.1f} long), "
        f"{2 * HY:.1f} wide, z {ZB:.1f}..{TOP:.1f}")
    for n, s in S.items():
        b, g, k = s.bounding_box().size, s.volume * D.FILAMENT_RHO * D.PRINT_MASS_FACTOR, len(s.solids())
        tot += g
        bad += k != 1
        say(f"  {n:16s} {k} solid {g:6.1f} g  {b.X:6.1f} x {b.Y:6.1f} x {b.Z:6.1f}")
    say(f"  prints {tot:.0f} g")
    for n, fb in fingers().items():
        k = "main_switch" if "main" in n else "estop"
        hit = [o for o in ("main_switch", "estop", "button", "shoulder_girdle_v6") if o != k and vol(fb, M[o]) > 1]
        say(f"  {'FAIL' if hit else 'PASS'}  {n}: {'hits ' + str(hit) if hit else 'room'}")
        bad += bool(hit)
    ns = list(A)
    for i, a in enumerate(ns):
        for b in ns[i + 1:]:
            v = vol(A[a], A[b])
            if v > 2:
                bad += 1
                say(f"  FAIL  overlap {a} / {b}: {v:.1f} mm3 at {(A[a] & A[b]).bounding_box()}")
    A["door_tilted"] = Pos(XA, 0, ZB + .4) * Rot(0, -7, 0) * Pos(-XA, 0, -ZB - .4) * S["rear_door_v9"]
    bd = M["power_lite"] + S["bms_carrier_v9"] + S["bms_holder_v9"] + M["bms"]
    A["boards_back"], A["boards_low"] = Pos(-4, 0, 0) * bd, Pos(-4, 0, -10) * bd
    z0, z1 = STRAP_Z[0] + .5, STRAP_Z[1] + STRAP_SLOT - .5             # a 20 x 3 strap through the slots and behind the bar
    A["strap_turn"] = box(TW[0] - .5, TW[1] + 4.0, -10, 10, z0, z1) - box(TW[0] - 1, TW[1] + 2.0, -11, 11, z0 + 3, z1 - 3)
    A["pack_up"] = Pos(0, 0, .5) * M["pack"]
    for n, (mv, st, k, obs) in PATHS.items():
        hit = next(((a, o, i) for i in range(1, k + 1) for a in mv for o in obs if vol(Pos(*(q * i for q in st)) * A[a], A[o]) > 2), None)
        say(f"  {'PASS' if hit is None else 'FAIL'}  {n}{'' if hit is None else ': hits ' + str(hit)}")
        bad += hit is not None
    for n, p in lead_routes().items():                                 # every lead's run, but the two ends at its plugs
        hit = next(((i, o) for i in range(1, len(p) - 2) for o in A if o not in ("door_tilted", "boards_back", "boards_low",
                    "strap_turn", "pack_up") and vol(_lead_rod(p[i], p[i + 1]), A[o]) > 1), None)
        say(f"  {'PASS' if hit is None else 'FAIL'}  lead {n}: {lead_length(p):.0f} mm{'' if hit is None else ', hits ' + str(hit)}")
        bad += hit is not None
    say("torso_v9: " + ("OK" if not bad else f"{bad} FAILED"))
    return not bad


def assembly():
    """The torso's parts and stand-ins, labelled and coloured, as one compound."""
    L = []
    for n, s in parts().items():
        o = Pos(0, 0, 0) * s
        o.label, o.color = n, COL[n]
        L.append(o)
    for n, (s, c) in mocks().items():
        o = Pos(0, 0, 0) * s
        o.label, o.color = n, c
        L.append(o)
    return Compound(label="torso_v9", children=L)


def main():
    ok = check()
    if "--step" in sys.argv:
        os.makedirs(OUT_STEP, exist_ok=True)
        export_step(assembly(), os.path.join(OUT_STEP, "torso_assembly_v9.step"))
    if "--figures" in sys.argv:
        import torso_figures_v9
        torso_figures_v9.main()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
