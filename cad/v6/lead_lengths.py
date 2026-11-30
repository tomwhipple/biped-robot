"""Per-hop servo-bus lead lengths off the v6 CAD (issue #77).

Every hop of the proposed 17-servo split-chain layout (docs/servo-map.md
§2.1 = firmware .../obs/bus_map.h's kBusPort chain) measured from the v6 CAD
constants, standing (idle) pose, mm. Each board port splits at the board
into one leg branch and one girdle branch.

A "hop" is ONE physical cable piece. The stock ST3215 lead is 150 mm
(docs/wiring.md "Servo bus"); the verdict column is against it. All spans
are GEOMETRIC MINIMA along the stated route: straight line between the
modelled plug faces, plus the fold loop of the joint crossed. No crimp
tails and no service loops beyond the stated folds. The "buy" column rounds
span + loop + WORK_SLACK up to 10 mm.

Model
-----
* Both ports of an ST3215 sit in the IDLER-side connector trench (the
  SV_CONN_L band 11.75..16.35 mm from the axis toward the cable end), the
  plug face ~2 mm proud of the real idler case face (SV_IDLER_CASE_FACE,
  -14.75). Each anchor below is therefore 14.05 mm toward the cable end and
  16.75 mm along the idler normal from the joint axis, carried through each
  servo's PLACEMENT exactly as the assembly mocks place them
  (assembly_v6's chain tables; check_assembly.servo_mock_*):
    hip yaw        servo_mock_z: case fore-aft in the v7 cell, hanging off
                   the cell ceiling, cable end AFT, idler faces UP; the lead
                   goes up through the slit in the pelvis's ceiling over the
                   trench and runs flat under the pack to the gap in front of
                   it (torso_v8.py), then up to the General Driver wall's top
                   windows.
    hip roll       servo_mock_x: the yaw carrier's bay, output end DOWN,
                   cable end UP, idler faces FORWARD (-x).
    hip pitch / knee / ankle pitch   servo_mock_y: the grip channel of the
                   link above, case hanging below the axis, cable end UP,
                   idler faces -y (both legs -- the leg parts are
                   translations, not mirrors; on the RIGHT leg the plug
                   side is OUTBOARD of the leg plane, on the LEFT it is
                   INBOARD: y = leg centre +/- 16.75 as the table prints it).
    ankle roll     mock_roll_servo_in_foot: case length along y across the
                   foot, horn FORWARD, cable end OUTBOARD; plugs on the AFT
                   (-x) face, routed "aft and up the ankle link's raceway"
                   (dimensions_v6.py:180) -- the raceway channel is not
                   drawn; straight-line minimum.
    neck           Rot(180,0,0)*servo_mock_z at the neck axis
                   (assembly_v6._torso_pieces): case standing, idler face
                   DOWN at the deck (neck_floor's well), cable end AFT; the
                   lead leaves through the neck floor's window toward +y and
                   rises beside the tube (docs/assembly.md 12). Anchor: 2 mm below the deck
                   top inside the well -- the neck floor's own lead window
                   (NECK_LEAD_WIN, x -17.35..-10.75) is cut through that
                   plate right under the trench.
    shoulder       shoulder_girdle_v6.shoulder_servo_mock: case fore-aft,
                   cable end AFT, idler faces INBOARD; its wall window is
                   cut OPEN TO THE TOP (shoulder_girdle_v6._pod), so the
                   leads leave upwards at the trench band: the bus-in lead
                   over the pod top and along the housing skin to the GD
                   slot, the elbow lead aft through the aft tie's slot
                   (shoulder_girdle_v6.lead_slot), onto its tie saddle, and across
                   the shoulder fold behind the pod.
    elbow          arm_v6.elbow_servo_mock: the case rides the UPPER arm,
                   running up it from the elbow axis, cable end toward the
                   shoulder, so the trench band is 11.75..16.35 mm ABOVE the
                   elbow axis; idler faces INBOARD on both arms (a mirror
                   pair): plug face at y +/-(ARM_Y - 16.75). The lead leaves
                   through the upper arm's web window just past the case's
                   cable end (elbow axis +37..+48) and runs up the back of
                   the web to the arm tie under the shoulder (#369), across
                   the shoulder fold to the girdle tie and in through the
                   girdle's aft-tie opening (#198). This hop crosses only the
                   SHOULDER fold (the arm below sweeps -90..+200 about the
                   shoulder): the elbow servo turns with the upper arm. The
                   two ties fix the free run across the fold at
                   LEAD_FREE_RUN, which fold_run() sizes by sweeping the ROM.
* Board end: the GD's servo bus edge is UP under the deck (dims.py:750);
  the leg leads go aft over it through its wall's top windows, the upper
  leads up through the board's deck slot; PORT is modelled at the
  PCB's aft face, the two 3-pin bus pads 20 mm either side of centre, at
  the board's top edge. The splitter of servo-map.md §2.1 is NOT SELECTED,
  so board->splitter is SPLITTER_LEAD of allowance, not a CAD number.
* What is NOT drawn (flagged, not invented): no raceway on the yaw carrier
  for the yaw->roll hop, no routed channel in the leg links (the webs carry
  cable WINDOWS only).

Fold loops: pi * (2.0 cable standoff + WIRE_BUNDLE/2) * ROM/180, in their
own column, never silently folded into a span. The shoulder->elbow hop is
the exception, because its strain relief fixes its loop: there the loop is
the tie spacing (dimensions_v6.LEAD_FREE_RUN) less the free run at the
hanging pose, and the spacing covers the swept maximum (fold_run).

Runs:    python cad/v6/lead_lengths.py
Test:    tests/test_lead_lengths.py pins every row against these constants.
"""
import functools
import math
import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from common import dimensions as D  # noqa: E402
import dimensions_v6 as V  # noqa: E402

STOCK_LEAD = 150.0    # docs/wiring.md "Servo bus" (stock 5264-3P lead)
WORK_SLACK = 40.0     # crimp tails + a service loop on top of span + loop
SPLITTER_LEAD = 30.0  # board port -> splitter stub; splitter part not selected

CONN_MID = sum(D.SV_CONN_L) / 2.0            # 14.05 toward the cable end
PLUG_R = -D.SV_IDLER_CASE_FACE + 2.0         # 16.75 plug-face standoff

DECK_TOP_Z = V.DECK_TOP_Z
HIP = V.HIP_SEP / 2.0                        # 42
_Z_BAND = D.SV_AXIS_FROM_REAR - CONN_MID     # 21.06: plug z, cable end up

# fixed points, assembly frame (x forward, y LEFT, z up)
PORT = {"A": (V.GD_PCB_X1 + 1.0, -20.0, DECK_TOP_Z + V.GD_TOP_Z),
        "B": (V.GD_PCB_X1 + 1.0, +20.0, DECK_TOP_Z + V.GD_TOP_Z)}
# leg branch (torso_v8): over the board's top edge and aft through the
# General Driver wall's top windows (y +-18, z -16..-6) into the battery
# layer, down the gap in front of the pack to the battery floor, then flat
# under the pack (between its foam pads) to the yaw servo's slit
_GD_WIN_Z = DECK_TOP_Z - 11.0
WALL_WIN = {"A": (sum(V.FWD_WALL_X) / 2, -18.0, _GD_WIN_Z),
            "B": (sum(V.FWD_WALL_X) / 2, +18.0, _GD_WIN_Z)}
_FRONT_GAP_X = (V.BATT_X[1] + V.FWD_WALL_X[0]) / 2
BATT_FLOOR = {"A": (_FRONT_GAP_X, -HIP, DECK_TOP_Z + V.CELL_TOP_Z + V.BATT_PAD_T / 2),
              "B": (_FRONT_GAP_X, +HIP, DECK_TOP_Z + V.CELL_TOP_Z + V.BATT_PAD_T / 2)}
# upper branch: up through the deck opening between the Pi and the General
# Driver (torso_v8 STACK_OPEN_X)
_STACK_OPEN_X = (V.PI_PCB_X1 + V.GD_PCB_X0 - V.GD_UNDER) / 2
GD_SLOT = {"A": (_STACK_OPEN_X, -20.0, DECK_TOP_Z),
           "B": (_STACK_OPEN_X, +20.0, DECK_TOP_Z)}
# yaw plug: over the trench, facing UP into the riser (ceiling underside +2):
_YAW_PLUG_Z = DECK_TOP_Z + (V.CELL_TOP_Z - D.WALL) + 2.0
YAW_PLUG = {"A": (-CONN_MID, -HIP, _YAW_PLUG_Z),
            "B": (-CONN_MID, +HIP, _YAW_PLUG_Z)}
# neck plug: idler face DOWN into the neck floor's well (face at the deck
# top plane, plug 2 mm proud below it), band mid toward the AFT cable end;
# leaves through the floor's window toward +y, up beside the tube:
NECK_PLUG = (V.NECK_X - CONN_MID, 0.0, DECK_TOP_Z - 2.0)
# shoulder lead's exit: up the open notch over the trench band (aft of the
# axis), at the inboard wall plane, over the pod top:
_POD_TOP = V.ARM_AXIS_Z + D.SV_WID / 2 + D.WALL   # 31.32, girdle's derived number
SHOULDER_EXIT = {"A": (V.ARM_SHOULDER_X - CONN_MID, -V.GIRDLE_WALL_Y0,
                       DECK_TOP_Z + _POD_TOP),
                 "B": (V.ARM_SHOULDER_X - CONN_MID, +V.GIRDLE_WALL_Y0,
                       DECK_TOP_Z + _POD_TOP)}
# elbow plug: the trench band's middle, above the elbow axis, but the
# CAD-measured hop below is what governs. The shoulder->elbow hop leaves the
# shoulder servo inside the girdle's pod and lands on the upper arm, across
# the shoulder joint, so the table carries the ASSEMBLY number (plug box to
# plug box, this file's --assembly) as the span for this hop.
SHOULDER_ELBOW_STRAIGHT = 129.5   # the assembly-measured plug-to-plug minimum, for reference only


def _girdle_tie(sgn=+1.0):
    """The lead's centre where the girdle tie holds it (#369): on the saddle
    behind the aft tie's opening (shoulder_girdle_v6.lead_tie_saddle), over
    the tie's tunnel, lying on the saddle's top (the opening's floor)."""
    import shoulder_girdle_v6 as SG
    return (SG.TIE_TUNNEL_X, sgn * sum(SG.LEAD_SLOT_Y) / 2.0,
            DECK_TOP_Z + SG.TIE_SADDLE_TOP + D.WIRE_BUNDLE / 2.0)


def _arm_tie(sgn=+1.0, shoulder=0.0):
    """The lead's centre where the arm tie holds it (#369): on the back of the
    upper arm's web, over the two tie slots under the head's end wall, with the
    shoulder at ``shoulder`` degrees (+ swings the arm backward, 0 = hanging;
    dimensions_v6.ARM_ROM)."""
    xa = V.ARM_WEB_X[0] - D.WIRE_BUNDLE / 2.0
    za = V.ARM_LEAD_TIE_Z
    t = math.radians(shoulder)
    return (V.ARM_SHOULDER_X + math.cos(t) * xa + math.sin(t) * za,
            sgn * (V.ARM_Y + sum(V.ARM_LEAD_TIE_Y) / 2.0),
            V.ARM_SHOULDER_Z - math.sin(t) * xa + math.cos(t) * za)


def _elbow_route(sgn=+1.0):
    """The shoulder -> elbow lead's route (#198, #369), left side (sgn +1; the
    right mirrors it), as the two polylines through CAD corners that the two
    ties fix, (girdle run, arm run). The GIRDLE RUN: up the pod's inboard
    notch to the pod top, inboard over the wall to the lead slot in the aft
    tie (shoulder_girdle_v6.lead_slot), down to the slot's floor, aft through
    it onto the saddle to the girdle tie. The ARM RUN: from the arm tie down
    the back of the arm's web to the window just above the elbow servo's case,
    and through it to the elbow plug. A lead 2.5 mm off every surface (its own
    radius), at the hanging pose. Between the two ties is the free run across
    the shoulder fold, fold_run()."""
    top = DECK_TOP_Z
    x_p = V.ARM_SHOULDER_X - CONN_MID                  # plug / notch column
    g = _girdle_tie(sgn)
    a = _arm_tie(sgn)
    z_win = top + V.ARM_AXIS_Z + sum(V.ARM_CABLE_WINDOW_Z) / 2.0
    girdle = [(x_p, sgn * V.GIRDLE_WALL_Y0, top + V.ARM_AXIS_Z),   # the plug
              (x_p, sgn * V.GIRDLE_WALL_Y0, top + _POD_TOP),       # up the notch
              (x_p, g[1], top + _POD_TOP),                         # inboard over the wall
              (x_p, g[1], g[2]),                                   # down to the slot's floor
              g]                                                   # aft through it onto the saddle
    arm = [a,
           (a[0], a[1], z_win),                                    # down the web's back
           ELBOW_WIN["B" if sgn > 0 else "A"]]                     # through the window to the plug
    return girdle, arm


def _route_length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


ELBOW_WIN = {"A": (V.ARM_SHOULDER_X, -(V.ARM_Y - PLUG_R),
                   V.ARM_ELBOW_Z + CONN_MID),
             "B": (V.ARM_SHOULDER_X, +(V.ARM_Y - PLUG_R),
                   V.ARM_ELBOW_Z + CONN_MID)}
# the two runs the ties fix, both sides alike
SHOULDER_ELBOW_FIXED = sum(_route_length(r) for r in _elbow_route())


@functools.lru_cache(maxsize=None)
def fold_run(step=10.0, grid=2.0):
    """The lead's FREE RUN across the shoulder fold, between the girdle tie and
    the arm tie (#369): the shortest path a lead of radius WIRE_BUNDLE/2 can
    take between them with the shoulder at each angle of its ROM, every
    ``step`` degrees, left side (the right is its mirror). The tie spacing,
    dimensions_v6.LEAD_FREE_RUN, has to cover the longest of these, and what
    it leaves over at the hanging pose is the fold loop.

    Model: a voxel grid (``grid`` mm) of what the lead cannot enter, each
    solid grown by the lead's radius: the girdle's pod with its lugs, its rail,
    the aft tie and clavicle bands, the saddle, the torso below the deck top,
    the shoulder horn's disc in the arm-to-girdle gap, and the upper arm's
    head and shaft as boxes, turned to the angle. The opening the lead
    arrives through is closed (the lead before the tie fills it). Shortest
    path by Dijkstra over the 26-neighbour graph, then pulled taut along lines
    of sight. A geometric minimum for a lead that bends freely: it ignores
    bend radius and the hand and forearm (120 mm and more below the arm
    tie). Returns {"hang": mm at shoulder 0, "max": mm, "at": deg of the max,
    "per_deg": {deg: mm}, "paths": {deg: [the taut path's corners]}}."""
    import numpy as np
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra
    import shoulder_girdle_v6 as SG

    r = D.WIRE_BUNDLE / 2.0 - 0.1            # grow each solid by the lead's radius
    top = DECK_TOP_Z
    ax_z = V.ARM_SHOULDER_Z
    xs = np.arange(-90.0, 70.0 + grid, grid)
    ys = np.arange(35.0, 135.0 + grid, grid)
    zs = np.arange(top - 70.0, top + 80.0 + grid, grid)
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")

    def box(x0, x1, y0, y1, z0, z1, x=X, y=Y, z=Z):
        return ((x > x0 - r) & (x < x1 + r) & (y > y0 - r) & (y < y1 + r)
                & (z > z0 - r) & (z < z1 + r))

    pz = lambda a, b: (top + a, top + b)     # noqa: E731  pelvis z -> world z
    fixed = box(SG.POD_X[0], SG.POD_X[1], SG.WY0, SG.LUG_Y0, *pz(0, SG.POD_TOP))
    fixed |= box(SG.LUG_X[0], SG.LUG_X[1], SG.LUG_Y0, SG.GRIP_Y1, *pz(0, SG.POD_TOP))
    fixed |= box(*SG.RAIL_X, SG.RAIL_Y0, SG.WY1, *pz(0, SG.BASE_T))
    fixed |= box(*SG.TIE_X, 0, SG.WY1, *pz(0, SG.POD_TOP))
    fixed |= box(*SG.CLAV_X, 0, SG.WY1, *pz(0, SG.POD_TOP))
    fixed |= box(*SG.TIE_SADDLE_X, *SG.TIE_SADDLE_Y, *pz(0, SG.TIE_SADDLE_TOP))
    fixed |= box(V.HOUSING_X[0], V.HOUSING_X[1], 0, V.HOUSING_HW, top - 400, top)
    fixed |= ((np.hypot(X - V.ARM_SHOULDER_X, Z - ax_z) < D.HORN_BOSS_D / 2 + 2.0)
              & (Y > SG.GRIP_Y1 - r) & (Y < V.ARM_Y))

    shape = X.shape
    lin = np.arange(X.size).reshape(shape)
    offs = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)
            if (i, j, k) > (0, 0, 0)]

    def node(p):
        return tuple(int(round((v - a[0]) / grid)) for v, a in zip(p, (xs, ys, zs)))

    def clear(p, q, free):
        n = int(max(abs(a - b) for a, b in zip(p, q)) / (grid / 2)) + 2
        return all(free[node([a + t * (b - a) for a, b in zip(p, q)])]
                   for t in np.linspace(0.0, 1.0, n))

    g0 = _girdle_tie(+1.0)
    out, paths = {}, {}
    deg = V.ARM_ROM["shoulder"][0]
    while deg <= V.ARM_ROM["shoulder"][1] + 1e-9:
        t = math.radians(deg)
        xw, zw = X - V.ARM_SHOULDER_X, Z - ax_z
        xa, za = math.cos(t) * xw - math.sin(t) * zw, math.sin(t) * xw + math.cos(t) * zw
        ya = Y - V.ARM_Y
        arm = box(V.ARM_WEB_X[0], V.ARM_HEAD_FRONT_X, -D.PLATE / 2 - D.HORN_BOSS_H,
                  V.ARM_SHAFT_Y[1], -40.0, 12.0, xa, ya, za)
        arm |= box(V.ARM_WEB_X[0], V.ARM_FRONT_X, *V.ARM_SHAFT_Y, -V.ARM_UPPER - 15.0, -40.0,
                   xa, ya, za)
        free = ~(fixed | arm)
        a0 = _arm_tie(+1.0, deg)
        gi, ai = node(g0), node(a0)
        free[gi] = free[ai] = True           # the ties hold the lead against a surface
        rows, cols, w = [], [], []
        for off in offs:
            sa = tuple(slice(max(0, -d), n - max(0, d)) for n, d in zip(shape, off))
            sb = tuple(slice(max(0, d), n - max(0, -d)) for n, d in zip(shape, off))
            m = free[sa] & free[sb]
            rows.append(lin[sa][m])
            cols.append(lin[sb][m])
            w.append(np.full(int(m.sum()), grid * math.sqrt(sum(o * o for o in off))))
        graph = csr_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))),
                           shape=(X.size, X.size))
        dist, pred = dijkstra(graph, directed=False, indices=lin[gi], return_predecessors=True)
        n = lin[ai]
        assert np.isfinite(dist[n]), f"no path for the lead at shoulder {deg:+.0f}"
        path = []
        while n >= 0:
            i, j, k = np.unravel_index(n, shape)
            path.append((xs[i], ys[j], zs[k]))
            n = pred[n]
        path = [g0] + path[::-1][1:-1] + [a0]
        taut, i = [path[0]], 0                # pull it taut: the furthest corner in sight
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not clear(path[i], path[j], free):
                j -= 1
            taut.append(path[j])
            i = j
        out[round(deg, 1)] = _route_length(taut)
        paths[round(deg, 1)] = [tuple(float(v) for v in q) for q in taut]
        deg += step
    at = max(out, key=out.get)
    return {"hang": out[0.0], "max": out[at], "at": at, "per_deg": out, "paths": paths}


# joint ROM (assembly degrees) each leg hop crosses:
ROM_LEG = {("hip yaw", "hip roll"): 90.0,        # hip yaw +-45
           ("hip roll", "hip pitch"): 110.0,     # hip roll +-55
           ("hip pitch", "knee"): 210.0,         # hip pitch -120..+90
           ("knee", "ankle"): 225.0,             # knee -95..+130
           ("ankle", "ankle roll"): 80.0}        # ankle pitch +-40
SHOULDER_FOLD = 290.0    # -90..+200 (the arm sweeps it, the lead rides it; fold_run sweeps it)

NOTE_YAW_ROLL = ("no raceway drawn on the yaw carrier for this hop; "
                 "straight-line minimum down the cell face")
NOTE_PITCH = ("link webs carry a cable WINDOW, not a routed channel; "
              "straight-line plug to plug")
NOTE_ANKLE_ROLL = ("the ankle link's raceway mentioned at dimensions_v6.py"
                   ":180 is not drawn; straight-line into the foot "
                   "bulkhead's cable window")
NOTE_NECK = ("out the neck floor's window toward +y, up through the deck "
             "aperture beside the neck tube")
NOTE_SH_IN = ("exits UP through the girdle's open notch (shoulder_girdle_v6"
              ".py:216), along the deck to the General Driver's slot")
NOTE_ARM = ("span is the ROUTE at the hanging pose (_elbow_route + fold_run): "
            "up the pod notch, aft through the girdle's aft-tie opening to the "
            "girdle tie, the free run across the shoulder fold to the arm tie, "
            "down the upper arm's web to the elbow plug (the straight "
            "plug-to-plug minimum, --assembly, is 129.5); loop = the tie "
            "spacing LEAD_FREE_RUN less the free run at the hanging pose; "
            "crosses the shoulder fold (290 deg) only -- the elbow servo "
            "rides the upper arm")


def _leg(side):
    """Chain-order plug anchors, board to foot. Port A = the robot's RIGHT
    (-y), port B the left. The leg parts are translations: the grip channel's
    plug face is at y = leg-plane - 16.75 on BOTH -- outboard of the right leg
    (-58.75), inboard of the left (+25.25) -- which is what makes the two
    ankle-roll hops differ by 11 mm."""
    s = -1.0 if side == "A" else 1.0
    y_leg = s * HIP
    return [
        ("port", PORT[side]),
        ("wall window", WALL_WIN[side]),
        ("battery floor", BATT_FLOOR[side]),
        ("hip yaw", YAW_PLUG[side]),
        ("hip roll", (-PLUG_R, y_leg, V.HIP_ROLL_Z + _Z_BAND)),
        ("hip pitch", (0.0, y_leg - PLUG_R, V.HIP_PITCH_Z + _Z_BAND)),
        ("knee", (0.0, y_leg - PLUG_R, V.KNEE_Z + _Z_BAND)),
        ("ankle", (0.0, y_leg - PLUG_R, V.ANKLE_PITCH_Z + _Z_BAND)),
        ("ankle roll", (-PLUG_R, s * (HIP + CONN_MID), V.ANKLE_ROLL_Z)),
    ]


# NOTE on the two anchors below: the assembly crosscheck (same file,
# --assembly) measures plug-box to plug-box, distance_to -- a MINIMUM over two
# boxes that span the full trench band. The constants spans target the same
# band-mid-to-band-mid figure; they agree to the box's own half-thickness
# (about 2-3 mm), and both are labelled geometric minima. The crosscheck is
# the verification that the placements above (frame transforms) are the ones
# the parts actually build -- run it in the venv.


def _upper(side):
    """Chain-order plug anchors, board to elbow. The neck rides port A's
    branch (servo-map.md §2.1)."""
    pts = [("port", PORT[side]), ("deck slot", GD_SLOT[side])]
    if side == "A":
        pts.append(("neck", NECK_PLUG))
    side_lbl = "R" if side == "A" else "L"
    pts.append((f"{side_lbl} shoulder", SHOULDER_EXIT[side]))
    pts.append((f"{side_lbl} elbow", ELBOW_WIN[side]))
    return pts


def _fold(rom_deg):
    return math.pi * (2.0 + D.WIRE_BUNDLE / 2.0) * rom_deg / 180.0


def rows():
    out = []

    def chain(side, anchors, roms, notes=None):
        for i, ((a, pa), (b, pb)) in enumerate(zip(anchors, anchors[1:])):
            span = math.dist(pa, pb)
            note = (notes or {}).get((a, b))
            if i == 0:
                span += SPLITTER_LEAD
                note = ((note + "; ") if note else "") + \
                    f"includes {SPLITTER_LEAD:.0f} mm board->splitter " \
                    "allowance (splitter not selected)"
            out.append(dict(side=side, a=a, b=b, span=span,
                            loop=_fold(roms[(a, b)]) if (a, b) in roms else 0.0,
                            note=note))

    for side in ("A", "B"):
        chain(side, _leg(side), ROM_LEG,
              notes={("hip yaw", "hip roll"): NOTE_YAW_ROLL,
                     ("hip roll", "hip pitch"): NOTE_PITCH,
                     ("hip pitch", "knee"): NOTE_PITCH,
                     ("knee", "ankle"): NOTE_PITCH,
                     ("ankle", "ankle roll"): NOTE_ANKLE_ROLL})
        up = _upper(side)
        side_lbl = "R" if side == "A" else "L"
        notes = {}
        if side == "A":
            notes[("neck", f"{side_lbl} shoulder")] = NOTE_SH_IN
        else:
            notes[("deck slot", f"{side_lbl} shoulder")] = NOTE_SH_IN
        chain(side, up, {}, notes=notes)
        # the shoulder -> elbow hop rides the arm across the shoulder fold;
        # its span is the route the two ties fix plus the free run between
        # them at the hanging pose, not the constants' straight line, and its
        # loop is what the tie spacing leaves over there (fold_run):
        last = out[-1]
        last["span"] = SHOULDER_ELBOW_FIXED + fold_run()["hang"]
        last["loop"] = V.LEAD_FREE_RUN - fold_run()["hang"]
        last["note"] = NOTE_ARM
    return out


def assembly_crosscheck(verbose=True):
    """Cross-check the constants table against the BUILT assembly:
    a 2 mm plug box standing 2 mm proud of the idler face over the whole
    trench footprint of the CANONICAL mock, carried to each servo's world
    placement by the SAME mock functions assembly_v6's chain table uses
    (check_assembly.servo_mock_* for the leg, shoulder_girdle_v6's and
    arm_v6's own mocks for the arm); hop span = the two boxes'
    distance_to. This catches a re-derived constant drifting from the
    parts. Needs build123d. Returns a dict keyed like the constants table.
    """
    import shoulder_girdle_v6 as SG
    import arm_v6
    from build123d import Box, Pos, Rot

    def plugbox_in_canonical():
        # canonical servo frame: axis +Y horn +Y, cable end -z, idler face
        # -y: plug box spanning the trench band in z and the case width in x,
        # 2 mm thick, its far face exactly 2.0 proud of the idler case face.
        # Box(align=None) is corner-anchored at the origin, so place by Pos:
        return (Pos(D.SV_CONN_HW * -1 - 2, D.SV_IDLER_CASE_FACE - 2.0,
                    -D.SV_CONN_L[1])
                * Box(D.SV_WID + 4, 2.0, D.SV_CONN_L[1] - D.SV_CONN_L[0],
                      align=None))

    # Per-servo plug boxes, carried to world by the SAME transforms the
    # assembly's chain table uses (the servo_mock_* definitions this mirrors;
    # SG.mirror / arm_v6._mirrored where the mirrored side applies):
    pbox = plugbox_in_canonical
    plugs = {}
    for side, sgn in (("R", -1.0), ("L", +1.0)):
        y = sgn * HIP
        plugs[f"servo_hip_yaw_{side}"] = (
            Pos(0, y, V.HIP_YAW_Z + D.SV_HORN_FACE) * Rot(0, 90, 0)
            * Rot(0, 0, -90) * pbox())
        plugs[f"servo_hip_roll_{side}"] = (
            Pos(0, y, V.HIP_ROLL_Z) * Rot(0, 180, 0) * Rot(0, 0, 90) * pbox())
        plugs[f"servo_hip_pitch_{side}"] = (
            Pos(0, y, V.HIP_PITCH_Z) * pbox())
        plugs[f"servo_knee_{side}"] = Pos(0, y, V.KNEE_Z) * pbox()
        plugs[f"servo_ankle_{side}"] = Pos(0, y, V.ANKLE_PITCH_Z) * pbox()
        ang = 90 if side == "L" else -90
        plugs[f"servo_ankle_roll_{side}"] = (
            Pos(0, y, V.ANKLE_ROLL_Z) * Rot(ang, 0, 0) * Rot(0, 180, 0)
            * Rot(0, 0, 90) * pbox())
        # shoulder_servo_mock: Pos(_AX, ARM_SERVO_MID_Y, _AZ) * Rot(0,90,0),
        # mirrored for R. ARM_SERVO_MID_Y is on +y for L:
        sh = (Pos(0, 0, DECK_TOP_Z)
              * Pos(V.ARM_SHOULDER_X, V.ARM_SERVO_MID_Y, V.ARM_AXIS_Z)
              * Rot(0, 90, 0)) * pbox()
        if side == "R":
            sh = SG.mirror(sh, SG.Plane.XZ)
        plugs[f"servo_shoulder_{side}"] = sh
        # elbow_servo_mock: the canonical mock turned end for end, upper arm
        el = Pos(V.ARM_SHOULDER_X, V.ARM_Y, V.ARM_ELBOW_Z) * Rot(0, 180, 0) * pbox()
        if side == "R":
            el = arm_v6._mirrored(el, "R")
        plugs[f"servo_elbow_{side}"] = el
    # the neck: torso_pieces' own placement (assembly_v6._torso_pieces:
    # Pos(V.NECK_X, 0, z + V.NECK_AXIS_Z) * Rot(180,0,0) * servo_mock_z()):
    plugs["servo_neck_R"] = (Pos(V.NECK_X, 0, DECK_TOP_Z + V.NECK_AXIS_Z)
                             * Rot(180, 0, 0) * Rot(0, 90, 0)
                             * Rot(0, 0, -90) * pbox())
    out = {}
    pairs = [("A", "servo_hip_yaw_R", "servo_hip_roll_R"),
             ("A", "servo_hip_roll_R", "servo_hip_pitch_R"),
             ("A", "servo_hip_pitch_R", "servo_knee_R"),
             ("A", "servo_knee_R", "servo_ankle_R"),
             ("A", "servo_ankle_R", "servo_ankle_roll_R"),
             ("A", "servo_neck_R", "servo_shoulder_R"),
             ("A", "servo_shoulder_R", "servo_elbow_R"),
             ("B", "servo_hip_yaw_L", "servo_hip_roll_L"),
             ("B", "servo_hip_roll_L", "servo_hip_pitch_L"),
             ("B", "servo_hip_pitch_L", "servo_knee_L"),
             ("B", "servo_knee_L", "servo_ankle_L"),
             ("B", "servo_ankle_L", "servo_ankle_roll_L"),
             ("B", "servo_shoulder_L", "servo_elbow_L")]
    out = {}
    for a, na, nb in pairs:
        out[(na, nb)] = plugs[na].distance_to(plugs[nb])
        if verbose:
            print(f"  assembly: {na} -> {nb}: {out[(na, nb)]:.1f} mm")
    return out


def render():
    print("# per-hop lead lengths, mm -- v6 CAD, ARMS=1, standing pose")
    print(f"# deck top z {DECK_TOP_Z:.2f}; stock lead {STOCK_LEAD:.0f} mm; "
          f"verdict vs span+loop <= {STOCK_LEAD - 20:.0f} (20 mm tail)")
    table = []
    for r in rows():
        need = r["span"] + r["loop"]
        buy = math.ceil((need + WORK_SLACK) / 10.0) * 10
        fits = "150 ok" if need <= STOCK_LEAD - 20 else "LONGER"
        hop = f"{r['a']} -> {r['b']}"
        table.append((r["side"], hop, round(r["span"], 1), round(r["loop"], 1),
                      round(need, 1), int(buy), fits, r["note"] or ""))
        line = (f"{r['side']:>2}  {hop:<30} span {r['span']:6.1f}  "
                f"loop {r['loop']:5.1f}  need {need:6.1f}  "
                f"buy ~{buy:4.0f}  {fits}")
        if r["note"]:
            line += f"\n     # {r['note']}"
        print(line)
    return table


if __name__ == "__main__":
    render()
    if "--assembly" in sys.argv:
        assembly_crosscheck()
