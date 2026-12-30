"""CAD-true inertials for the v6 plant: per-body <inertial> from the printed
parts' STLs (build/v6/stl, PETG density x print factor), the servos from their
case mocks at their CAD places, and the pack, boards and bearings at their real
places (cad/v6/dimensions_v6.py), in the body frames sim/gen_plant_v6.py uses.
Prints the per-body table and, with --write, writes build/v6/sim/bimo_biped_v6ar.xml --
the committed plant, which is THE ROBOT AS DRAWN:

  * 17 joints and 17 position actuators: 6 per leg, the neck, and per arm the
    shoulder pitch and the elbow. The arms are the generator's as-drawn arm
    (the get-up plant r6_asdrawn: girdle-mounted shoulder servos, CAD servo
    placement, the elbow servo on the upper arm), with every arm number taken
    from dimensions_v6 (ARM_*), and
    the arms' rest pose (qpos0) FOLDED, ARM_REST = shoulder -15 / elbow -95
    (gen_plant_v6 DesignParams.arm_hold / arm_elbow_hold: the joint angles still read
    0 = hanging).
  * the robot's servos (DESIGN.md section 4): an STS3250 (74.5 g) at each
    hip roll, an STS3215 (55 g) everywhere else. --servo-plan B is 17 x
    STS3215; 3250 puts STS3250s at the six roll + knee joints.
  * the glued hip yoke (hip_yoke_glued_roll + hip_yoke_glued_pitch, two prints
    glued into one rigid link), the girdle, the neck floor, the
    arm links, the bearing housing, and the two hip-yaw bearings (6810-2RS)
    split between the housing and the carriers.

    .venv/bin/python sim/build_v6_inertia.py                      # print the per-body table
    .venv/bin/python sim/build_v6_inertia.py --write              # regenerate build/v6/sim/bimo_biped_v6ar.xml (+ CAD meshes, CAD-fitted collision)
    .venv/bin/python sim/build_v6_inertia.py --armless -o /tmp/armless.xml --write
    .venv/bin/python sim/build_v6_inertia.py --measured-stops [--asbuilt-legs] --write
                       # build/v6/sim/bimo_biped_v6ar_meas.xml [v6legs_meas]: the joint stops measured on
                       # the robot 2026-11-02 (gen_plant_v6.measured_stops), policy ranges unchanged
    .venv/bin/python sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --write
                       # build/v6/sim/bimo_biped_v6legs_meas_sole.xml: v6legs_meas with the sole friction
                       # measured on the robot 2026-11-04 (gen_plant_v6.measured_sole)
    .venv/bin/python sim/build_v6_inertia.py --measured-stops --measured-sole --write
                       # build/v6/sim/bimo_biped_v6ar_meas_sole.xml: the armed (v9) body on the same
                       # measured sole -- the full robot's walking plant (2026-12-18, #417)
    .venv/bin/python sim/build_v6_inertia.py --hang --asbuilt-legs --write
                       # build/v6/sim/bimo_biped_v6legs_hang.xml: the legs-only body on the test stand
    .venv/bin/python sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split --write
                       # build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml: v6legs_meas_sole with the
                       # best-estimate mass split (#364; docs/design-v6/2026-11-29-mass-split.md), opt-in

Body frames (torso origin = the hip yaw axis on the centreline, at the yaw horn
face; leg and arm bodies at their joint axes; see gen_plant_v6): each mass
lands in the body whose joint moves it.
    torso      pelvis, torso shell + power cover, bearing housing, yaw servos, pack, boards, wiring, neck
               servo, neck floor, girdle + both shoulder servos (or
               neck_collar, armless), the bearings' outer halves
    head       head (shell + face fused) + camera
    _hip_yaw   yaw carrier + hip-roll servo + the bearing's inner half
    _hip       hip_yoke_glued_roll + hip_yoke_glued_pitch (glued into one link)
    _thigh / _shin / _ankle_blk   leg_link_v6 / leg_link_v6 / ankle_link + their servo
    _foot      foot + silicone sole + the ankle-roll servo
    _arm       arm_upper_v6 + its glued head insert + the elbow servo (its case runs up the upper arm)
    _forearm   arm_fore_v6

For studies, plant_xml(p, m3250_g) returns the same plant for a DesignParams
p (arms added unless arms=False) with m3250_g grams at all six roll and knee
places (V.SERVO_3250_JOINTS_SIX), whatever the plan.
"""
from __future__ import annotations

import argparse
import dataclasses
import functools
import os
import re
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "cad", "v6"))
sys.path.insert(0, os.path.join(HERE, "..", "cad"))
sys.path.insert(0, os.path.join(HERE, ".."))

import trimesh  # noqa: E402
import paths  # noqa: E402
import dimensions_v6 as V  # noqa: E402
from gen_plant_v6 import DesignParams, build_xml, measured_sole, measured_stops, SV_T  # noqa: E402

STL = paths.V6_STL
RHO = V.D.FILAMENT_RHO * V.D.PRINT_MASS_FACTOR * 1e-3   # kg/mm^3
# the sole is a 2 mm silicone sheet cut to the outline (not printed): solid,
# so no print factor; 1.21 g/cm^3 stands until a cut sole is weighed (silicone 1.1-1.2)
RHO_SOLE = 1.21e-3 * 1e-3


def asdrawn(p: DesignParams | None = None, rest: tuple = V.ARM_REST) -> DesignParams:
    """p with the robot's arms as drawn (the r6_asdrawn get-up plant's arm
    options), every number from dimensions_v6, at rest = (shoulder, elbow) deg."""
    p = p or DesignParams()
    y_default = p.deck_w / 2 + SV_T / 2 + 0.004          # the generator's torso-hugging arm plane
    return dataclasses.replace(
        p, arms=True, arm_elbow=True, arm_cad_servos=True, arm_elbow_servo_upper=True, arm_girdle=True,
        arm_len=V.ARM_UPPER / 1e3, arm_fore_len=V.ARM_FORE / 1e3,
        arm_shoulder_x=V.ARM_SHOULDER_X / 1e3, arm_z=V.ARM_SHOULDER_ABOVE_YAW / 1e3,
        arm_shoulder_y_extra=round(V.ARM_Y / 1e3 - y_default, 6),
        arm_hold=rest[0], arm_elbow_hold=rest[1], shoulder_phys=tuple(V.ARM_ROM["shoulder"]))


def design_torso(p: DesignParams) -> bool:
    """True for the robot as designed (torso_v9: anything with a head or arms); False for the
    legs-only body as built, which stands on the torso_v8 that was printed."""
    return bool(p.head or p.arms)


V9_TORSO = ("pelvis_v9", "tray_v9", "frame_v9", "switch_panel_v9", "rear_door_v9", "front_cover_v9",
            "bms_carrier_v9", "bms_holder_v9", "sd_door_v9", "usb_door_v9")   # and the roof (roof_v9, or roof_v9_armless)


def asbuilt_legs(p: DesignParams | None = None) -> DesignParams:
    """p as the robot stood on the bench on 2026-10-24: the v6 legs only. The
    torso carries the General Driver control board on its frame and nothing else
    -- no battery pack (tethered), no Pi, no power module, no head, no neck
    servo, no arms. The 12 leg servos stay (hip yaw, roll, pitch, knee, ankle,
    ankle roll per leg); the hip rolls are the STS3250s as in the committed plant.
    These are the ONLY DesignParams that differ from the defaults."""
    return dataclasses.replace(p or DesignParams(), head=False, m_battery=0.0, m_pi4=0.0,
                               m_power=0.0, m_neck_servo=0.0, m_head=0.0, arms=False)


# ------------------------------------------------------------------ mass items
def mesh_props(path, offset_mm, rho=RHO, mirror_y=False, mass=None):
    """(mass kg, com m, I about the com kg m^2) of an STL placed at offset_mm;
    `mass` (kg) overrides the density (a servo's catalogue mass on its mock)."""
    m = trimesh.load(path, force="mesh")
    if mirror_y:
        m.apply_scale([1, -1, 1])
        m.fix_normals()
    m.apply_translation(offset_mm)
    # Several exported STLs are not strictly watertight (tessellation slivers
    # at fillets); trimesh's fill_holes leaves every one's volume unchanged
    # (checked 2026-09-29) and needs networkx, so it is not called: the plant
    # comes out byte-identical on any box.
    vol = abs(m.volume)
    r = rho if mass is None else mass / vol
    com = m.center_mass * 1e-3
    I = m.moment_inertia * r * 1e-6      # mm^5 * kg/mm^3 -> kg mm^2 -> kg m^2
    return vol * r, com, I


def box_props(mass, center_mm, size_mm):
    c = np.array(center_mm) * 1e-3
    s = np.array(size_mm) * 1e-3   # full sizes
    I = mass / 12.0 * np.diag([s[1] ** 2 + s[2] ** 2, s[0] ** 2 + s[2] ** 2, s[0] ** 2 + s[1] ** 2])
    return mass, c, I


def ring_props(mass, r0_mm, r1_mm, z0_mm, z1_mm, x_mm=0.0, y_mm=0.0):
    """a hollow cylinder about a vertical axis (a bearing ring)."""
    r0, r1, h = r0_mm * 1e-3, r1_mm * 1e-3, (z1_mm - z0_mm) * 1e-3
    izz = mass / 2 * (r0 ** 2 + r1 ** 2)
    ixx = mass / 12 * (3 * (r0 ** 2 + r1 ** 2) + h ** 2)
    return mass, np.array([x_mm, y_mm, (z0_mm + z1_mm) / 2]) * 1e-3, np.diag([ixx, ixx, izz])


def combine(items):
    """items: [(mass, com, I_about_com)] -> (mass, com, I_about_com, diag, quat)"""
    M = sum(m for m, _, _ in items)
    com = sum(m * c for m, c, _ in items) / M
    I = np.zeros((3, 3))
    for m, c, Ic in items:
        d = c - com
        I += Ic + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    w, v = np.linalg.eigh(I)
    # eigh's eigenvector signs are arbitrary and differ between LAPACK builds
    # (scipy 1.18.0 vs 1.18.1 flipped the arms' frames): pin each axis so its
    # largest component is positive, then keep the frame right-handed --
    # the committed plant must regenerate byte-identically on any machine
    for k in range(3):
        if v[np.argmax(np.abs(v[:, k])), k] < 0:
            v[:, k] *= -1
    if np.linalg.det(v) < 0:
        v[:, 0] *= -1
    q = trimesh.transformations.quaternion_from_matrix(np.vstack([np.hstack([v, [[0], [0], [0]]]), [0, 0, 0, 1]]))
    return M, com, I, w, q


@functools.lru_cache(maxsize=None)
def _mock_stl(key):
    """STL (temp file) of a servo case mock placed in its body frame, built
    from the same mocks and placements cad/v6/assembly_v6.py uses."""
    from build123d import Pos, Rot, export_stl
    from common import mocks as CA
    import shoulder_girdle_v6 as SG
    import arm_v6
    zdeck = V.GIRDLE_Z - V.HIP_YAW_Z            # the deck the neck and the shoulders stand on (torso_v9)
    solids = {
        # the yaw servos as built (torso_v8: case aft) and as designed (torso_v9: turned half round, case forward)
        "yaw_L": lambda: Pos(0, V.HIP_SEP / 2, V.D.SV_HORN_FACE) * CA.servo_mock_z(idler_disc=False),
        "yaw_R": lambda: Pos(0, -V.HIP_SEP / 2, V.D.SV_HORN_FACE) * CA.servo_mock_z(idler_disc=False),
        "yaw9_L": lambda: Pos(0, V.HIP_SEP / 2, V.D.SV_HORN_FACE) * Rot(0, 0, 180) * CA.servo_mock_z(idler_disc=False),
        "yaw9_R": lambda: Pos(0, -V.HIP_SEP / 2, V.D.SV_HORN_FACE) * Rot(0, 0, 180) * CA.servo_mock_z(idler_disc=False),
        "neck": lambda: Pos(V.NECK_X, 0, zdeck + V.NECK_AXIS_Z) * Rot(180, 0, 0) * CA.servo_mock_z(),
        "shoulder_L": lambda: Pos(0, 0, zdeck) * SG.shoulder_servo_mock("L"),
        "shoulder_R": lambda: Pos(0, 0, zdeck) * SG.shoulder_servo_mock("R"),
        "roll": lambda: Pos(0, 0, V.HIP_ROLL_Z - V.HIP_YAW_Z) * CA.servo_mock_x(),
        "pitch": lambda: CA.servo_mock_y(),
        "foot_L": lambda: _foot_roll_mock("L"),
        "foot_R": lambda: _foot_roll_mock("R"),
        "elbow_L": lambda: Pos(0, 0, -V.ARM_UPPER) * arm_v6.elbow_servo_mock("L"),
        "elbow_R": lambda: Pos(0, 0, -V.ARM_UPPER) * arm_v6.elbow_servo_mock("R"),
    }
    path = os.path.join(tempfile.gettempdir(), f"v6inertia_{os.getpid()}_{key}.stl")
    export_stl(solids[key](), path)
    return path


def _foot_roll_mock(side):
    import assembly_v6 as A
    return A.mock_roll_servo_in_foot(side)


def servo(key, grams):
    return mesh_props(_mock_stl(key), [0, 0, 0], mass=grams * 1e-3)


# the hip link as built: two prints glued into one rigid link, both in the link frame
HIP_YOKE_PIECES = ("hip_yoke_glued_roll", "hip_yoke_glued_pitch")


def stl(name):
    return os.path.join(STL, name + ".stl")


def have(name):
    return os.path.exists(stl(name))


SERVO_PLANS = {"hips": V.SERVO_3250_JOINTS, "B": (), "3250": V.SERVO_3250_JOINTS_SIX}


# ---- the best-estimate mass split of the legs-only robot (2026-11-29, #364;
# docs/design-v6/2026-11-29-mass-split.md). Nothing was weighed but the whole robot:
# 1621 g with its pack (2026-11-10) and 1538 g without (2026-11-01), kitchen scale.
# The CAD sums above leave out the fasteners and the servo leads, put a 40 g wiring
# lump in the torso, and carry no pack. split=True adds them at their bodies and
# scales the PETG prints (the least-known mass: PRINT_MASS_FACTOR is a guess) so the
# whole body weighs SPLIT_TOTAL_G. Bought parts keep their catalogue or weighed mass.
SPLIT_TOTAL_G = 1621.0
# the pack as carried: 1621 - 1538 g. Tom (2026-11-06): the v5 pack, a Tattu 850 mAh
# 3S, 70 g; the other 13 g (its strap and leads) are not located and ride with it
SPLIT_PACK_G = 83.0
SPLIT_PACK_MM = (30.0, 60.0, 23.0)   # x, y, z: the listing's 60 x 30 x 23, transverse in the bay
# fastener masses (g), stainless, from their sizes (not weighed): M2.5 x 8 flat-head
# self-tapper, M2.5 x 5 the same, M2.5 x 6 pan; ISO 7380 M3 button heads x 5 / 6 / 8
FASTENER_G = {"M2.5x8": 0.32, "M2.5x5": 0.23, "M2.5x6": 0.25, "M3x5": 0.40, "M3x6": 0.44, "M3x8": 0.53}
LEAD_G = 2.0      # one stock 150 mm 5264-3P servo lead (estimate); a lead between two
#                   servos is split between their bodies
# per body: (fasteners {size: count}, servo leads) -- docs/bom.md section 6, per leg; each
# disc's 4 M3 screws ride the link that clamps the disc, each case screw the servo's body
SPLIT_EXTRAS = {
    "torso": ({"M2.5x8": 9, "M2.5x5": 8, "M2.5x6": 4}, 0.0),   # housing 5 + front cover 4, yaw stators,
    #                                                            the board's 4 (assumed)
    "hip_yaw": ({"M2.5x8": 8, "M3x5": 4}, 1.0),         # carrier walls, yaw disc; yaw->roll, roll->pitch halves
    "hip": ({"M3x6": 8, "M3x8": 4, "M3x5": 4}, 0.0),     # roll horn + idler, pitch horn + idler discs
    "thigh": ({"M2.5x8": 6, "M3x5": 4, "M3x6": 4}, 1.0),  # leg link: case screws, knee horn + idler pads
    "shin": ({"M2.5x8": 6, "M3x5": 4, "M3x6": 4}, 1.0),
    "ankle_blk": ({"M2.5x8": 6, "M3x5": 8}, 1.0),        # ankle link: case screws, the ankle-roll tines
    "foot": ({"M2.5x8": 6}, 0.5),                       # tabs and bosses
}
# the torso's wiring as built: per leg the board -> hip-yaw lead and half the yaw -> roll lead
# (3 leads), and the pack's power lead to the board (~4 g, estimate); it replaces the
# WIRING_MASS lump at the lump's place
SPLIT_TORSO_WIRING_G = 3 * LEAD_G + 4.0


def split_extras_g(body):
    """grams of fasteners and leads the split adds to `body` ('torso' or a leg body without its side)."""
    f, leads = SPLIT_EXTRAS[body]
    return sum(FASTENER_G[k] * n for k, n in f.items()) + leads * LEAD_G


def servo_grams(joint, plan="hips", m3250_g=None):
    """the servo mass at a roll or knee joint: m3250_g at all six places when
    given (studies), else the plan's STS3250 or STS3215 mass."""
    if m3250_g is not None:
        return m3250_g if joint in V.SERVO_3250_JOINTS_SIX else V.SERVO_MASS_3215
    return V.SERVO_MASS_3250 if joint in SERVO_PLANS[plan] else V.SERVO_MASS_3215


def _torso_v8(p, pr, g15, zdeck, split):
    """The torso's mass items as built: torso_v8, the legs-only body's."""
    torso = "torso_v8" + ("" if p.arms else "_armless")
    carrier = "yaw_carrier_v6"
    for n in ("pelvis_v8", torso, "front_cover_v8", "power_cover_v8", "power_bracket_v8", "balance_park_v8",
              "switch_pod_v8", "battery_door_v8", carrier,
              "yaw_bearing_housing"):
        if not have(n):
            raise FileNotFoundError(f"{stl(n)} missing -- export it: "
                                    f"{'' if p.arms else 'ARMS=0 '}python cad/v6/parts_v6.py --only {n}")
    # ---- torso
    t = [pr("pelvis_v8", [0, 0, zdeck]), pr(torso, [0, 0, zdeck]),
         pr("front_cover_v8", [0, 0, zdeck])]
    if p.m_battery > 0 or p.m_power > 0:   # the pack bay's door and the power cover
        t += [pr("power_cover_v8", [0, 0, zdeck]), pr("battery_door_v8", [0, 0, zdeck]),
              pr("switch_pod_v8", [0, 0, zdeck])]   # the cap's pod (its toggles are not weighed yet)
    t += [pr("yaw_bearing_housing", [0, 0, zdeck]), servo("yaw_L", g15), servo("yaw_R", g15)]
    if p.head:   # the neck servo and its floor ride the deck
        t += [servo("neck", g15), pr("neck_floor", [0, 0, zdeck])]
    if p.m_battery > 0:
        t.append(box_props(V.BATT_MASS * 1e-3, [(V.BATT_X[0] + V.BATT_X[1]) / 2, 0, zdeck + (V.BATT_Z[0] + V.BATT_Z[1]) / 2], [V.BATT[1], V.BATT[0], V.BATT[2]]))
    if p.m_pi4 > 0:
        t.append(box_props(V.PI4_MASS * 1e-3, [(V.PI_PCB_X0 + V.PI_COMP_X) / 2, (V.PI_Y[0] + V.PI_Y[1]) / 2, zdeck + V.PI_CZ], [V.PI_COMP_TOP + V.PI_PCB_T, V.PI_OUTLINE[0], V.PI_OUTLINE[1]]))
    t.append(box_props(V.GD_MASS * 1e-3, [(V.GD_PCB_X0 + V.GD_COMP_X) / 2, 0, zdeck + (V.GD_BOT_Z + V.GD_TOP_Z) / 2], [V.D.BOARD_GD_COMP + V.D.BR_PCB_T, V.D.BOARD_GD_OUTLINE[0], V.D.BOARD_GD_OUTLINE[1]]))
    if p.m_power > 0:   # power lite, and its BMS on the BMS bracket
        t.append(box_props(V.PWR_MASS * 1e-3, [(V.PWR_X[0] + V.PWR_X[1]) / 2, (V.PWR_Y[0] + V.PWR_Y[1]) / 2,
                                                zdeck + (V.PWR_Z[0] + V.PWR_Z[1]) / 2], [V.PWR_BOARD[1], V.PWR_BOARD[0], V.PWR_BOARD[2]]))
        t.append(box_props(V.BMS_MASS * 1e-3, [V.BMS_C[0], V.BMS_C[1], zdeck + V.BMS_C[2]],
                           [V.BMS_BOX[1], V.BMS_BOX[0], V.BMS_BOX[2]]))
        t.append(pr("power_bracket_v8", [0, 0, zdeck]))
        t.append(pr("balance_park_v8", [0, 0, zdeck]))
    t.append(box_props((SPLIT_TORSO_WIRING_G if split else V.WIRING_MASS) * 1e-3, [-10, 0, zdeck - 20], [60, 80, 20]))
    if split:   # the pack on the bay's floor (the battery layer), centred on the cells' place (assumed)
        t.append(box_props(SPLIT_PACK_G * 1e-3, [(V.BATT_X[0] + V.BATT_X[1]) / 2, 0,
                                                zdeck + V.BATT_Z[0] + SPLIT_PACK_MM[2] / 2], SPLIT_PACK_MM))
    if p.arms:
        t += [pr("shoulder_girdle_v6", [0, 0, zdeck]),
              pr("shoulder_cheek_v6", [0, 0, zdeck]),        # one cheek part: the right pod's is
              pr("shoulder_cheek_v6", [0, 0, zdeck], mirror_y=True),   # its mirror (shoulder_girdle_v6)
              servo("shoulder_L", g15), servo("shoulder_R", g15)]
    elif p.head:
        t.append(pr("neck_collar", [0, 0, zdeck]))
    return t


def _torso_v9(p, pr, g15, zdeck):
    """The torso's mass items as designed (torso_v9): its prints, the turned yaw servos, the pack
    behind them, power lite and the protection board over it, the Pi and the General Driver
    forward, and the girdle, the neck and the shoulders on the deck V.TORSO_TOP_Z higher."""
    import torso_v9 as T
    zg = zdeck + V.TORSO_TOP_Z
    roof = "roof_v9" + ("" if p.arms else "_armless")
    for n in V9_TORSO + (roof, "yaw_bearing_housing"):
        if not have(n):
            raise FileNotFoundError(f"{stl(n)} missing -- export it: "
                                    f"{'' if p.arms else 'ARMS=0 '}python cad/v6/parts_v6.py --only {n}")
    mid = lambda a: (a[0] + a[1]) / 2                                   # noqa: E731
    t = [pr(n, [0, 0, zdeck]) for n in V9_TORSO + (roof, "yaw_bearing_housing")]
    t += [servo("yaw9_L", g15), servo("yaw9_R", g15)]
    if p.head:
        t += [servo("neck", g15), pr("neck_floor", [0, 0, zg])]
    if p.m_battery > 0:
        t.append(box_props(V.BATT_MASS * 1e-3, [mid(T.PACK_X), 0, zdeck + (T.PF + T.PTOP) / 2], [V.BATT[2], V.BATT[0], V.BATT[1]]))
    if p.m_pi4 > 0:
        t.append(box_props(V.PI4_MASS * 1e-3, [T.PI_X0 + (V.PI_COMP_TOP + V.PI_PCB_T) / 2, T.PI_Y0 + V.PI_OUTLINE[0] / 2,
                                               zdeck + (T.PI_Z0 + T.PI_Z1) / 2], [V.PI_COMP_TOP + V.PI_PCB_T, V.PI_OUTLINE[0], V.PI_OUTLINE[1]]))
    t.append(box_props(V.GD_MASS * 1e-3, [T.GD_X0 + (V.D.BOARD_GD_COMP + V.D.BR_PCB_T) / 2, mid(T.GD_Y), zdeck + mid(T.GD_Z)],
                       [V.D.BOARD_GD_COMP + V.D.BR_PCB_T, V.D.BOARD_GD_OUTLINE[0], V.D.BOARD_GD_OUTLINE[1]]))
    if p.m_power > 0:   # power lite, parts aft, and the protection board on its carrier's forward face
        t.append(box_props(V.PWR_MASS * 1e-3, [T.XP + V.PWRB_T - V.PWR_BOARD[2] / 2, T.PL_Y0 + V.PWRB_OUTLINE[0] / 2,
                                               zdeck + T.PLB + V.PWRB_OUTLINE[1] / 2], [V.PWR_BOARD[2], V.PWRB_OUTLINE[0], V.PWRB_OUTLINE[1]]))
        t.append(box_props(V.PCM_MASS * 1e-3, [T.CAR[1] + V.PCM_H / 2, mid(T.BMS_Y), zdeck + mid(T.BMS_Z)], [V.PCM_H, V.PCM_L, V.PCM_W]))
    t.append(box_props(V.WIRING_MASS * 1e-3, [-10, 0, zdeck - 20], [60, 80, 20]))
    if p.arms:
        t += [pr("shoulder_girdle_v6", [0, 0, zg]),
              pr("shoulder_cheek_v6", [0, 0, zg]),          # one cheek part: the right pod's is
              pr("shoulder_cheek_v6", [0, 0, zg], mirror_y=True),   # its mirror (shoulder_girdle_v6)
              servo("shoulder_L", g15), servo("shoulder_R", g15)]
    elif p.head:
        t.append(pr("neck_collar", [0, 0, zg]))
    return t


def bodies(p: DesignParams, m3250_g: float | None = None, plan: str = "hips", split: bool = False,
           print_scale: float | None = None):
    """dict body -> list of (mass kg, com m, I) in the BODY frame.
    plan: the servo set (SERVO_PLANS); m3250_g overrides it with that mass at
    all six roll and knee places. split: the best-estimate mass split (SPLIT_*,
    the legs-only body): the fasteners and leads smeared over each body, the
    torso's wiring as built, the pack in its bay, and every PETG print x
    print_scale (default: split_print_scale(p), which makes the whole SPLIT_TOTAL_G)."""
    if split and (p.arms or p.head or p.m_battery > 0 or p.m_pi4 > 0 or p.m_power > 0):
        raise ValueError("the mass split is of the legs-only body (asbuilt_legs)")
    if split and print_scale is None:
        print_scale = split_print_scale(p, m3250_g, plan)
    rho = RHO * (print_scale if split else 1.0)

    def pr(name, offset, mirror_y=False):      # a PETG print
        return mesh_props(stl(name), offset, rho=rho, mirror_y=mirror_y)
    g15 = V.SERVO_MASS_3215
    g_roll, g_knee, g_aroll = (servo_grams(j, plan, m3250_g) for j in ("hip_roll", "knee", "ankle_roll"))
    zdeck = V.DECK_TOP_Z - V.HIP_YAW_Z          # pelvis-local z = 0 is the deck top
    carrier = "yaw_carrier_v6"
    brg_kg = V.YAW_BRG_MASS_G * 1e-3
    ri, ro = V.YAW_BRG_ID / 2, V.YAW_BRG_OD / 2
    bz0, bz1 = V.YAW_BRG_BAND_Z
    out = {}
    if design_torso(p):
        t = _torso_v9(p, pr, g15, zdeck)
    else:
        t = _torso_v8(p, pr, g15, zdeck, split)
    for sgn in (1, -1):   # the bearing's outer half rides the housing, on the torso
        t.append(ring_props(brg_kg / 2, (ri + ro) / 2, ro, bz0, bz1, 0, sgn * V.HIP_SEP / 2))
    out["torso"] = t
    # ---- head (frame: the neck horn face)
    if p.head:
        out["head"] = [pr("head", [0, 0, 0]),
                       box_props(V.CAM3_MASS * 1e-3, [V.HEAD_D / 2 - 5, 0, V.HEAD_BASE_T + V.CAM_Z_ABOVE_HORN], [2, 25, 24])]
    # ---- legs (the same parts both sides; the feet are a mirrored pair)
    for side in ("L", "R"):
        hy = [pr(carrier, [0, 0, 0]), servo("roll", g_roll),
              ring_props(brg_kg / 2, ri, (ri + ro) / 2, bz0, bz1)]      # the bearing's inner half turns with the leg
        out[f"{side}_hip_yaw"] = hy
        out[f"{side}_hip"] = [pr(n, [0, 0, 0]) for n in HIP_YOKE_PIECES]
        out[f"{side}_thigh"] = [pr("leg_link_v6", [0, 0, 0]), servo("pitch", g15)]
        out[f"{side}_shin"] = [pr("leg_link_v6", [0, 0, 0]), servo("pitch", g_knee)]
        out[f"{side}_ankle_blk"] = [pr("ankle_link", [0, 0, 0]), servo("pitch", g15)]
        z_foot = -V.ANKLE_ROLL_Z + V.TPU_SOLE_T
        out[f"{side}_foot"] = [pr(f"foot_{side}", [0, 0, z_foot]),
                               mesh_props(stl(f"sole_tpu_{side}"), [0, 0, z_foot], rho=RHO_SOLE),
                               servo(f"foot_{side}", g_aroll)]
        if p.arms:
            out[f"{side}_arm"] = [pr(f"arm_upper_v6_{side}", [0, 0, 0]),
                                  pr(f"arm_head_insert_v6_{side}", [0, 0, 0]),   # glued in (#199), arm frame
                                  servo(f"elbow_{side}", g15)]
            out[f"{side}_forearm"] = [pr(f"arm_fore_v6_{side}", [0, 0, 0])]
    if split:
        for name, items in out.items():
            out[name] = items + [smear(items, split_extras_g(name if name == "torso" else name[2:]) * 1e-3)]
    return out


def smear(items, kg):
    """kg spread like the body itself: at its CoM, with its inertia scaled (fasteners and leads
    spread along a link and its joints)."""
    M, com, I, _, _ = combine(items)
    return kg, com, I * (kg / M)


def split_print_scale(p, m3250_g=None, plan="hips"):
    """the factor on every PETG print's mass that makes bodies(p, split=True) weigh SPLIT_TOTAL_G
    (the whole is linear in it)."""
    def total(k):
        return sum(m for items in bodies(p, m3250_g, plan, split=True, print_scale=k).values() for m, _, _ in items)
    t1, t2 = total(1.0), total(2.0)
    return 1.0 + (SPLIT_TOTAL_G * 1e-3 - t1) / (t2 - t1)


def inertial_xml(name, items):
    M, com, I, w, q = combine(items)
    return (f'<inertial pos="{com[0]:.4f} {com[1]:.4f} {com[2]:.4f}" quat="{q[0]:.4f} {q[1]:.4f} {q[2]:.4f} {q[3]:.4f}" '
            f'mass="{M:.4f}" diaginertia="{w[0]:.4e} {w[1]:.4e} {w[2]:.4e}"/>'), M, com


def plant_xml(p: DesignParams, m3250_g: float | None = None, verbose: bool = False,
              arms: bool = True, plan: str = "hips", split: bool = False):
    """the generator's MJCF with the CAD-true <inertial> blocks patched in.
    arms=True adds the as-drawn arms (asdrawn()) unless p already has them.
    split=True: the best-estimate mass split (bodies(split=True); the legs-only body).
    Returns (xml text, total mass kg)."""
    import re
    if arms and not p.arms:
        p = asdrawn(p)
    B = bodies(p, m3250_g, plan, split=split)
    total = 0.0
    blocks = {}
    if verbose:
        print(f"{'body':14s} {'mass g':>7s}  com (mm)")
    for name, items in B.items():
        xml, M, com = inertial_xml(name, items)
        blocks[name] = xml
        total += M
        if verbose:
            print(f"{name:14s} {1e3*M:7.1f}  ({1e3*com[0]:+6.1f}, {1e3*com[1]:+6.1f}, {1e3*com[2]:+6.1f})")
    if verbose:
        print(f"{'TOTAL':14s} {1e3*total:7.1f}")
    if design_torso(p):   # the generator's torso, as tall as torso_v9: its deck, its head and its collision box
        p = dataclasses.replace(p, batt_layer_h=p.batt_layer_h + V.TORSO_TOP_Z / 1e3)
    src = build_xml(p)
    for name, xml in blocks.items():
        # insert the inertial right after the body's first joint/freejoint line
        pat = re.compile(rf'(<body name="{name}"[^>]*>\n\s*<(?:freejoint|joint)[^>]*/>[^\n]*\n)')
        src, n = pat.subn(lambda mo: mo.group(1) + "        " + xml + "\n", src, count=1)
        if n == 0:
            raise RuntimeError(f"could not place the inertial for body {name!r}")
    servos = (f"{m3250_g:g} g servos at the six roll and knee places" if m3250_g is not None else
              {"hips": "STS3250 at the hip rolls, STS3215 elsewhere", "B": "STS3215 everywhere",
               "3250": "STS3250 at the rolls and knees"}[plan])
    tag = f"CAD-true inertials, {servos}, hip-yaw bearings 6810-2RS"
    if split:
        tag += (f"; the best-estimate mass split, {SPLIT_TOTAL_G:g} g with the pack "
                f"(PETG x {split_print_scale(p, m3250_g, plan):.4f}, #364)")
    return src.replace("GENERATED by sim/gen_plant_v6.py", f"GENERATED by sim/gen_plant_v6.py + build_v6_inertia.py ({tag})"), total


def dress(src, out_path, arms=True, collision=True, head=True, legcol_r=None):
    """src with the CAD visual meshes (sim/add_cad_meshes.py), for a plant
    written to out_path (mesh paths are relative to it), and with collision=True
    its collision primitives fitted to the same CAD parts (sim/fit_cad_collision.py;
    legcol_r: fit_cad_collision.fit's thigh/shank capsule radius)."""
    import add_cad_meshes
    src = add_cad_meshes.dress(src, os.path.dirname(os.path.abspath(out_path)), arms=arms, head=head)
    if collision:
        import fit_cad_collision
        src = fit_cad_collision.fit(src, arms=arms, head=head, legcol_r=legcol_r)
    return src


def committed_xml(path=paths.v6_plant("bimo_biped_v6ar.xml")):
    """exactly what `build_v6_inertia.py --write` writes to build/v6/sim/bimo_biped_v6ar.xml."""
    src, _ = plant_xml(DesignParams(), None)
    return dress(src, path)


LEGS_XML = paths.v6_plant("bimo_biped_v6legs.xml")


def committed_legs_xml(path=LEGS_XML):
    """exactly what `build_v6_inertia.py --asbuilt-legs --write` writes to build/v6/sim/bimo_biped_v6legs.xml."""
    src, _ = plant_xml(asbuilt_legs(), None, arms=False)
    return dress(src, path, arms=False, head=False)


# ---- the measured-stops plants (2026-11-02): gen_plant_v6.measured_stops() on the
# committed plants' parameters, written next to them. bimo_biped_v6legs.xml and
# bimo_biped_v6ar.xml are NOT touched (tests/test_plant_measured.py regenerates both).
LEGS_MEAS_XML = paths.v6_plant("bimo_biped_v6legs_meas.xml")
AR_MEAS_XML = paths.v6_plant("bimo_biped_v6ar_meas.xml")
# Inter-leg capsule radius for the measured plants. Onset (deg) of the first inter-leg
# contact, one hip rolled INWARD, the leg geoms only (thigh + shank), against the CAD
# parts' convex hulls in the same MuJoCo poses (which reproduce cad_probe2: 27.94 mm at
# 10 deg / 13.8 at 20 with the other leg at -70, CAD 27.94 / 14.42):
#                                  CAD hulls   r 21.9 (old)   r 25.0
#   other leg at 0 (shins)            8.3          9.0           7.6
#   other leg pitched -70 (thighs)   29.3         33.7          29.4
#   other leg pitched -45            24.4         29.1          25.2
#   other leg pitched -37            22.7         27.3          23.6
#   L in, R pitched -68              28.8         33.6          29.3
#   thighs up 90/90, yaw cross        9.6         10.6           9.0
# 25 mm is within 0.9 deg of the CAD in every pose (the half-width: up to 4.8 deg late).
# The feet (col_foot, the foot + sole box) are unchanged: first contact 6.15 deg with the
# other leg at 0 (gap 0.9 mm at 6, CAD 1.18 mm; the CAD's exact surfaces touch at 8).
MEAS_LEGCOL_R = 0.025


def committed_meas_xml(legs=True):
    """exactly what `build_v6_inertia.py --measured-stops [--asbuilt-legs] --write` writes."""
    if legs:
        src, _ = plant_xml(measured_stops(asbuilt_legs()), None, arms=False)
        return dress(src, LEGS_MEAS_XML, arms=False, head=False, legcol_r=MEAS_LEGCOL_R)
    src, _ = plant_xml(measured_stops(), None)
    return dress(src, AR_MEAS_XML, legcol_r=MEAS_LEGCOL_R)


# ---- the measured-sole plant (2026-11-04): gen_plant_v6.measured_sole() on the legs-only
# measured-stops plant -- the sole friction measured on the robot (mu 0.5, no torsional brake,
# pad priority) on "flat" pads. Every other plant is untouched (tests/test_plant_sole.py).
LEGS_MEAS_SOLE_XML = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")


def committed_meas_sole_xml():
    """exactly what `build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --write` writes."""
    src, _ = plant_xml(measured_sole(measured_stops(asbuilt_legs())), None, arms=False)
    return dress(src, LEGS_MEAS_SOLE_XML, arms=False, head=False, legcol_r=MEAS_LEGCOL_R)


# ---- the armed robot with the measured sole (2026-12-18, #417): bimo_biped_v6ar_meas with the same
# measured_sole() pads -- the full v9 body on the sole the legs-only walking recipe trains on, so a
# walking run on the armed plant changes the body and nothing else (docs/design-v6/2026-12-18-walk-v9.md).
AR_MEAS_SOLE_XML = paths.v6_plant("bimo_biped_v6ar_meas_sole.xml")


def committed_ar_meas_sole_xml():
    """exactly what `build_v6_inertia.py --measured-stops --measured-sole --write` writes."""
    src, _ = plant_xml(measured_sole(measured_stops()), None)
    return dress(src, AR_MEAS_SOLE_XML, legcol_r=MEAS_LEGCOL_R)


# ---- the hanging plant: the legs-only body with its torso welded to the world HANG_RAISE_M above
# stand height, feet free -- the test-stand analogue `sim/sil_twin.py --hang` compares to the bench.
LEGS_HANG_XML = paths.v6_plant("bimo_biped_v6legs_hang.xml")
HANG_RAISE_M = 0.1


def hung(src):
    """The plant `src` with its torso welded HANG_RAISE_M above where it stands."""
    def raised(m):
        return f'{m.group(1)}{float(m.group(2)) + HANG_RAISE_M:.5f}{m.group(3)}'
    src, n = re.subn(r'(<body name="torso" pos="0 0 )([-0-9.]+)(")', raised, src)
    assert n == 1, "no torso body to hang"
    assert "<equality>" not in src, "the plant already has an <equality> block"
    return src.replace("</mujoco>", '  <equality>\n    <weld body1="torso"/>\n  </equality>\n</mujoco>')


def committed_hang_xml():
    """exactly what `build_v6_inertia.py --hang --asbuilt-legs --write` writes to build/v6/sim/bimo_biped_v6legs_hang.xml."""
    return hung(committed_legs_xml(LEGS_HANG_XML))


# ---- the mass-split plant (2026-11-29, #364): the measured-sole plant with the best-estimate
# mass split (bodies(split=True): 1621 g, the pack in its bay, fasteners and leads at their
# bodies). Opt-in: nothing trains or grades on it unless asked (--xml / GRADE_XML / GATE_XML).
LEGS_MEAS_SOLE_SPLIT_XML = paths.v6_plant("bimo_biped_v6legs_meas_sole_split.xml")


def committed_split_xml():
    """exactly what `build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split --write` writes."""
    src, _ = plant_xml(measured_sole(measured_stops(asbuilt_legs())), None, arms=False, split=True)
    return dress(src, LEGS_MEAS_SOLE_SPLIT_XML, arms=False, head=False, legcol_r=MEAS_LEGCOL_R)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--servo-plan", choices=tuple(SERVO_PLANS), default="hips",
                    help="hips: STS3250 (74.5 g) at the hip rolls; B: STS3215 (55 g) everywhere; "
                         "3250: STS3250 at the hip roll / knee / ankle roll")
    ap.add_argument("--all-3215", action="store_true", help="the same as --servo-plan B")
    ap.add_argument("--armless", action="store_true", help="the ARMS=0 variant (13 actuators)")
    ap.add_argument("--no-meshes", action="store_true",
                    help="leave out the CAD visual meshes (sim/add_cad_meshes.py; no physics either way)")
    ap.add_argument("--no-cad-collision", action="store_true",
                    help="keep the generator's collision primitives instead of fitting them to the CAD")
    ap.add_argument("--asbuilt-legs", action="store_true",
                    help="the body as built on 2026-10-24: the 12 leg servos and the control board on the "
                         "torso frame, no pack, Pi, head, neck or arms (asbuilt_legs); writes "
                         "build/v6/sim/bimo_biped_v6legs.xml unless -o is given")
    ap.add_argument("--measured-stops", action="store_true",
                    help="the joint stops measured on the robot 2026-11-02 (gen_plant_v6.measured_stops) "
                         "and the fitted inter-leg capsules (MEAS_LEGCOL_R), policy ranges unchanged; "
                         "writes build/v6/sim/bimo_biped_v6legs_meas.xml (--asbuilt-legs) or "
                         "build/v6/sim/bimo_biped_v6ar_meas.xml unless -o is given")
    ap.add_argument("--measured-sole", action="store_true",
                    help="the sole friction measured on the robot 2026-11-04 (gen_plant_v6.measured_sole: "
                         "mu 0.5, torsional 0, pad priority, 'flat' pads); appends _sole to the output "
                         "name (build/v6/sim/bimo_biped_v6legs_meas_sole.xml with --measured-stops --asbuilt-legs)")
    ap.add_argument("--hang", action="store_true",
                    help="weld the torso to the world HANG_RAISE_M above stand height, feet free (the test "
                         "stand); appends _hang to the output name (build/v6/sim/bimo_biped_v6legs_hang.xml with "
                         "--asbuilt-legs)")
    ap.add_argument("--mass-split", action="store_true",
                    help="the best-estimate mass split (#364, docs/design-v6/2026-11-29-mass-split.md): "
                         "fasteners and servo leads at their bodies, the pack in its bay, the prints scaled "
                         "to the robot's 1621 g; needs --asbuilt-legs; appends _split to the output name "
                         "(build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml with --measured-stops "
                         "--measured-sole --asbuilt-legs)")
    ap.add_argument("-o", "--out", default=None)
    a = ap.parse_args(argv)
    if a.out is None:
        if a.measured_stops:
            a.out = LEGS_MEAS_XML if a.asbuilt_legs else AR_MEAS_XML
        else:
            a.out = LEGS_XML if a.asbuilt_legs else paths.v6_plant("bimo_biped_v6ar.xml")
        if a.measured_sole:
            a.out = a.out[:-len(".xml")] + "_sole.xml"
        if a.mass_split:
            a.out = a.out[:-len(".xml")] + "_split.xml"
        if a.hang:
            a.out = a.out[:-len(".xml")] + "_hang.xml"
    p = asbuilt_legs() if a.asbuilt_legs else DesignParams()
    if a.measured_stops:
        p = measured_stops(p)
    if a.measured_sole:
        p = measured_sole(p)
    if a.asbuilt_legs:
        a.armless = True
    plan = "B" if a.all_3215 else a.servo_plan
    if a.mass_split and not a.asbuilt_legs:
        ap.error("--mass-split is the legs-only body's: add --asbuilt-legs")
    src, total = plant_xml(p, None, verbose=True, arms=not a.armless, plan=plan, split=a.mass_split)
    if a.write and not a.no_meshes:
        src = dress(src, a.out, arms=not a.armless, collision=not a.no_cad_collision, head=p.head,
                    legcol_r=MEAS_LEGCOL_R if a.measured_stops else None)
    if a.hang:
        src = hung(src)
    if a.write:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as f:
            f.write(src)
        import mujoco
        m = mujoco.MjModel.from_xml_path(a.out)
        print(f"wrote {a.out}: nu {m.nu}, nq {m.nq}, total mass {sum(m.body_mass):.3f} kg")


if __name__ == "__main__":
    main()
