"""Per-hop servo-bus lead lengths off the v6 CAD (issue #77).

Every hop of the 17-servo layout (docs/servo-map.md §2.1, docs/wiring.md:
four branches off power lite's J4-J7) measured from the v6 CAD, standing
(idle) pose, mm. J4 and J6 are the legs, J5 the neck and the right arm, J7
the left arm.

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
    hip yaw        servo_mock_z turned half round: case fore-aft in its
                   cell, hanging off the cell ceiling, cable end FORWARD,
                   idler faces UP; its plugs come up through the pelvis's
                   ceiling into the computer bay. The lead from power lite's
                   J4 / J6 is torso_v9.lead_routes(): aft off the header,
                   down beside the pack's +y end, forward through the port in
                   the tray's wall and the bulkhead, along the bay's floor.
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
                   DOWN at the deck (neck_floor's well), cable end AFT. Its
                   plugs are over the neck floor's window (NECK_LEAD_WIN),
                   which opens into the gap between power lite's carrier and
                   the bulkhead: J5's lead comes over power lite's top edge
                   and up that gap (torso_v9.lead_routes()).
    shoulder       shoulder_girdle_v6.shoulder_servo_mock: case fore-aft,
                   cable end AFT, idler faces INBOARD; its wall window is
                   cut OPEN TO THE TOP (shoulder_girdle_v6._pod), so the
                   leads leave upwards at the trench band: the bus-in lead
                   over the pod top and down the deck's aperture beside the
                   neck tube (torso_v9.lead_routes()), the elbow lead aft through the aft tie's slot
                   (shoulder_girdle_v6.lead_slot) and round the pod.
    elbow          arm_v6.elbow_servo_mock: the case rides the UPPER arm,
                   running up it from the elbow axis, cable end toward the
                   shoulder, so the trench band is 11.75..16.35 mm ABOVE the
                   elbow axis; idler faces INBOARD on both arms (a mirror
                   pair): plug face at y +/-(ARM_Y - 16.75). The lead leaves
                   through the upper arm's web window just past the case's
                   cable end (elbow axis +37..+48) and runs up the back of
                   the web to the shoulder, round the pod's aft lug and in
                   through the girdle's aft-tie slot (#198). This hop crosses only the
                   SHOULDER fold (the arm below sweeps -20..+270 about the
                   shoulder): the elbow servo turns with the upper arm. NO
                   strain relief is drawn at the shoulder.
* Board end: power lite's branch headers J4-J7, on its +y edge, plugs
  pointing aft into the back bay (torso_v9.mock_plugs). The first hop of
  each branch is torso_v9.lead_routes(): a corner-to-corner route through
  the torso, which torso_v9's self-check runs a 3 mm rod along.
* What is NOT drawn (flagged, not invented): no raceway on the yaw carrier
  for the yaw->roll hop, no routed channel in the leg links (the webs carry
  cable WINDOWS only), and no strain relief at the shoulder fold.

Fold loops: pi * (2.0 cable standoff + WIRE_BUNDLE/2) * ROM/180, in their
own column, never silently folded into a span.

Runs:    python cad/v6/lead_lengths.py
Test:    tests/test_lead_lengths.py pins every row against these constants.
"""
import math
import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from common import dimensions as D  # noqa: E402
import dimensions_v6 as V  # noqa: E402

STOCK_LEAD = 150.0    # docs/wiring.md "Servo bus" (stock 5264-3P lead)
WORK_SLACK = 40.0     # crimp tails + a service loop on top of span + loop

CONN_MID = sum(D.SV_CONN_L) / 2.0            # 14.05 toward the cable end
PLUG_R = -D.SV_IDLER_CASE_FACE + 2.0         # 16.75 plug-face standoff

DECK_TOP_Z = V.GIRDLE_Z                       # the deck the girdle, the neck and the arms stand on
PELVIS_Z = V.DECK_TOP_Z                      # torso_v9's frame origin
HIP = V.HIP_SEP / 2.0                        # 42
_Z_BAND = D.SV_AXIS_FROM_REAR - CONN_MID     # 21.06: plug z, cable end up

# fixed points, assembly frame (x forward, y LEFT, z up)
# yaw plug: over the trench, forward of the axis (the case is turned), facing
# UP through the pelvis's ceiling (torso_v9.mock_plugs):
_YAW_PLUG_Z = PELVIS_Z + (V.CELL_TOP_Z - D.WALL) + 2.0
YAW_PLUG = {"A": (+CONN_MID, -HIP, _YAW_PLUG_Z),
            "B": (+CONN_MID, +HIP, _YAW_PLUG_Z)}
# neck plug: idler face DOWN into the neck floor's well (face at the deck
# top plane, plug 2 mm proud below it), band mid toward the AFT cable end;
# its leads drop through the floor's window:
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


def _elbow_route(sgn=+1.0):
    """The shoulder -> elbow lead's route (#198), as a polyline of corners
    through the CAD constants, left side (sgn +1; the right mirrors it): up the
    pod's inboard notch to the pod top, inboard over the wall to the lead slot
    in the aft tie (shoulder_girdle_v6.lead_slot), down to the slot's floor
    and aft through it, out round the pod's aft lug, outboard past the cheek
    to the upper arm's window column, down the back of the arm's web to the
    window just above the elbow servo's case, and through it to the elbow
    plug. At the hanging pose, a lead 2.5 mm off every surface (its own
    radius); the corners are CAD constants, not a swept measurement."""
    import shoulder_girdle_v6 as SG
    top = DECK_TOP_Z
    r = D.WIRE_BUNDLE / 2.0
    x_p = V.ARM_SHOULDER_X - CONN_MID                  # plug / notch column
    y_slot = sgn * sum(SG.LEAD_SLOT_Y) / 2.0
    z_run = top + SG.TIE_H + r + 1.0                   # the lead rests on the slot's floor
    x_out = SG.LUG_X[0] - r                            # round the pod's aft lug rim
    y_arm = sgn * (V.ARM_Y + sum(V.ARM_CABLE_WINDOW_Y) / 2.0)
    x_web = V.ARM_WEB_X[0] - r                         # the web's back
    z_win = top + V.ARM_AXIS_Z + sum(V.ARM_CABLE_WINDOW_Z) / 2.0
    return [(x_p, sgn * V.GIRDLE_WALL_Y0, top + V.ARM_AXIS_Z),   # the plug
            (x_p, sgn * V.GIRDLE_WALL_Y0, top + _POD_TOP),       # up the notch
            (x_p, y_slot, top + _POD_TOP),                       # inboard over the wall
            (x_p, y_slot, z_run),                                # down to the slot's floor
            (x_out, y_slot, z_run),                              # aft through the slot
            (x_out, y_arm, z_run),                               # outboard past the cheek
            (x_web, y_arm, z_run),                               # forward to the arm's web
            (x_web, y_arm, z_win),                               # down its back
            ELBOW_WIN["B" if sgn > 0 else "A"]]                  # through the window to the plug


def _route_length(pts):
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))

ELBOW_WIN = {"A": (V.ARM_SHOULDER_X, -(V.ARM_Y - PLUG_R),
                   V.ARM_ELBOW_Z + CONN_MID),
             "B": (V.ARM_SHOULDER_X, +(V.ARM_Y - PLUG_R),
                   V.ARM_ELBOW_Z + CONN_MID)}
SHOULDER_ELBOW_SPAN = _route_length(_elbow_route())     # the hop's length, both sides alike

# joint ROM (assembly degrees) each leg hop crosses:
ROM_LEG = {("hip yaw", "hip roll"): 90.0,        # hip yaw +-45
           ("hip roll", "hip pitch"): 110.0,     # hip roll +-55
           ("hip pitch", "knee"): 210.0,         # hip pitch -120..+90
           ("knee", "ankle"): 225.0,             # knee -95..+130
           ("ankle", "ankle roll"): 80.0}        # ankle pitch +-40
SHOULDER_FOLD = 290.0    # -20..+270 (the arm sweeps it, the lead rides it; -90..+200 until 2026-12-18, #417)

NOTE_YAW_ROLL = ("no raceway drawn on the yaw carrier for this hop; "
                 "straight-line minimum down the cell face")
NOTE_PITCH = ("link webs carry a cable WINDOW, not a routed channel; "
              "straight-line plug to plug")
NOTE_ANKLE_ROLL = ("the ankle link's raceway mentioned at dimensions_v6.py"
                   ":180 is not drawn; straight-line into the foot "
                   "bulkhead's cable window")
NOTE_NECK = ("over power lite's top edge, down the gap behind its carrier, "
             "up through the neck floor's window")
NOTE_SH_IN = ("up the deck's aperture beside the neck tube, then over the "
              "girdle to the pod's open notch (shoulder_girdle_v6.py:216): "
              "that last run is a straight line")
NOTE_ARM = ("span is the ROUTE (_elbow_route): up the pod notch, aft through "
            "the girdle's aft-tie slot, round the pod's aft lug, down the "
            "upper arm's web to the elbow plug (the straight plug-to-plug "
            "minimum, --assembly, is 129.5); crosses the shoulder fold "
            "(290 deg) only -- the elbow servo rides the upper arm; NO "
            "strain relief drawn at the shoulder")


def _leg(side):
    """Chain-order plug anchors, board to foot. Port A = the robot's RIGHT
    (-y), port B the left. The leg parts are translations: the grip channel's
    plug face is at y = leg-plane - 16.75 on BOTH -- outboard of the right leg
    (-58.75), inboard of the left (+25.25) -- which is what makes the two
    ankle-roll hops differ by 11 mm."""
    s = -1.0 if side == "A" else 1.0
    y_leg = s * HIP
    return [
        ("J4" if side == "A" else "J6", None),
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
    """Chain-order plug anchors, power lite to elbow: J5 carries the neck and
    the right arm, J7 the left arm (servo-map.md §2.1)."""
    side_lbl = "R" if side == "A" else "L"
    pts = [("J5", None), ("neck", NECK_PLUG)] if side == "A" else [("J7", None)]
    pts.append((f"{side_lbl} shoulder", SHOULDER_EXIT[side]))
    pts.append((f"{side_lbl} elbow", ELBOW_WIN[side]))
    return pts


def torso_routes():
    """{(a, b): mm} for the hops that run inside the torso: torso_v9's routes,
    each checked there against every part it passes."""
    import torso_v9
    names = {"J4 -> R hip yaw": ("J4", "hip yaw"), "J6 -> L hip yaw": ("J6", "hip yaw"), "J5 -> neck": ("J5", "neck"),
             "neck -> R shoulder": ("neck", "R shoulder"), "J7 -> L shoulder": ("J7", "L shoulder")}
    R = torso_v9.lead_routes()
    return {names[n]: torso_v9.lead_length(R[n]) for n in names}


def _fold(rom_deg):
    return math.pi * (2.0 + D.WIRE_BUNDLE / 2.0) * rom_deg / 180.0


def rows():
    out = []

    routed = torso_routes()

    def chain(side, anchors, roms, notes=None):
        for (a, pa), (b, pb) in zip(anchors, anchors[1:]):
            note = (notes or {}).get((a, b))
            if (a, b) in routed:
                span = routed[(a, b)]
                note = ((note + "; ") if note else "") + "the route in the torso (torso_v9.lead_routes), corner to corner"
            else:
                span = math.dist(pa, pb)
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
        notes = {("neck", "R shoulder"): NOTE_SH_IN, ("J7", "L shoulder"): NOTE_SH_IN, ("J5", "neck"): NOTE_NECK}
        chain(side, up, {}, notes=notes)
        # the shoulder -> elbow hop rides the arm across the shoulder fold;
        # its span is the assembly-measured number, not the constants
        # straight-line (see the note by SHOULDER_ELBOW_SPAN):
        last = out[-1]
        last["span"] = _route_length(_elbow_route(+1.0 if side == "B" else -1.0))
        last["loop"] = _fold(SHOULDER_FOLD)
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
            Pos(0, y, V.HIP_YAW_Z + D.SV_HORN_FACE) * Rot(0, 0, 180) * Rot(0, 90, 0)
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
