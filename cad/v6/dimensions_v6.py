"""v6 body -- single source of truth for every NEW or CHANGED dimension (mm).

Everything the v5 parts already pinned about the servo (case, horn/idler
discs, screw rows, rib/platform detents, seat faces, countersinks, walls,
fits) is imported unchanged from ../dimensions.py as `D` and re-exported; a
v6 part must take a servo-interface number from `D`, never retype it. What
changes for v6 is the KINEMATICS (ankle roll, 84 mm hips, 110 mm segments),
the FOOT, the TORSO (Pi 4B, bigger pack, neck + head) and the LEG LINK's
section. Design record: docs/design-v6/2026-09-13-design-record.md; the numbers below are
the ones the gates were run with (sim/gen_plant_v6.py DesignParams must
agree -- tests/test_v6_design_gates.py pins the shared ones).

Frames (same as v5): +X forward, +Y robot-left, +Z up. Every pitch joint has
the servo HORN on +Y; the same part serves both legs by TRANSLATION except
the FOOT, which is asymmetric (sole biased outboard) and comes as a mirrored
pair. Part-local frames: the part's upper joint axis through the origin.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from common import dimensions as D  # noqa: E402

# ----------------------------------------------------------------------------
# servos
# ----------------------------------------------------------------------------
# STS3250 == STS3215 case, horn, idler, screw rows (vendor: 45.22 x 24.72 x
# 35 mm, same 4x M3 on O14 discs). Only the mass differs. The robot
# (DESIGN.md section 4; design record 2026-09-13 section 14.4a): an STS3250 at
# each HIP ROLL, STS3215s everywhere else, the ankle rolls and knees with a
# raised position-loop P.
SERVO_3250_JOINTS = ("hip_roll",)                             # 2x STS3250
# the six-joint STS3250 set of the original assignment (design record
# section 8): the studies that bracket a mixed set read it (parts_v6
# SERVO_PLAN=3250, sim/build_v6_inertia.plant_xml(m3250_g=...))
SERVO_3250_JOINTS_SIX = ("hip_roll", "ankle_roll", "knee")
SERVO_MASS_3215 = 55.0
SERVO_MASS_3250 = 74.5

# --- disc screws: M3 button heads into a servo's horn or idler disc --------
# The discs are tapped through a thin FLANGE at the O14 bolt circle: 2.5 mm on
# the horn, 2.1 on the idler (D.HORN_THREAD / D.DISC_THREAD; bench-measured and
# confirmed on the vendor STEP). A screw must engage at least
# D.DISC_THREAD_MIN_ENGAGE and no deeper than the flange -- a longer one
# bottoms out and jacks the joint apart -- so the LENGTH follows the stack
# under the head, and there are no washers. Thread reaching the hole, by
# nominal length: M3x6 5.6 (bench), M3x8 7.6, M3x5 4.6 (the same 0.4 short as
# the measured M3x6; confirm on the first joint).
DISC_SCREW_THREAD = {5: 4.6, 6: D.DISC_SCREW_THREAD, 8: D.ROLL_DISC_SCREW_THREAD}


def disc_screw(stack, side):
    """(length, engagement, flange) of the SHORTEST M3 button head that
    engages a `side` ("horn" | "idler") disc through `stack` mm under its head
    within the rule above."""
    flange = D.HORN_THREAD if side == "horn" else D.DISC_THREAD
    for length in sorted(DISC_SCREW_THREAD):
        eng = DISC_SCREW_THREAD[length] - stack
        if D.DISC_THREAD_MIN_ENGAGE - 1e-9 <= eng <= flange + 1e-9:
            return length, eng, flange
    raise ValueError(f"no M3 disc screw engages a {side} disc through a {stack:.2f} mm stack")

# ----------------------------------------------------------------------------
# kinematics
# ----------------------------------------------------------------------------
HIP_SEP = 84.0          # leg centre-to-centre (v5: 66). 24+ mm between the
                        # feet's inner edges even with the wider soles below,
                        # and a battery-wide channel between the yaw cells
ROLL_TO_PITCH = D.ROLL_TO_PITCH        # 50, hip yokes unchanged
THIGH = 110.0           # hip-pitch axis -> knee axis (v5: 90)
SHIN = 110.0            # knee axis -> ankle-PITCH axis (v5: 90)
LINK_DROP = THIGH       # leg_link_v6 upper axis -> lower axis (== THIGH == SHIN)
# Ankle: the pitch servo HANGS below the pitch axis inside the ankle link
# (every joint on the robot is built this way), and the ankle link forks in
# the X-Z plane down onto the ROLL servo, which lies across the foot with its
# output axis fore-aft. 57, not the hip's 50: the roll servo lies across the
# foot (case length along Y, cable end OUTBOARD), so as the ankle rolls its
# TOP EDGE rises; the point of that edge directly under the pitch servo's
# outboard case face (y = SV_TOPFACE = 17.35) rises 12.36*cos(phi) +
# 17.35*sin(phi) above the roll axis = 18.5 at ANKLE_ROLL_ROM 25 deg, and the
# pitch servo's case bottom / the grip plates sit at ANKLE_PITCH_TO_ROLL - 36
# above the roll axis -> 21.0, i.e. 2.5 mm of air. (First cut used the case's
# 10.11 inboard END corner and got 54; the assembly sweep found the two
# servo bodies touching at 18 deg -- cad/v6/check_assembly_v6.py, 2026-09-14.)
ANKLE_PITCH_TO_ROLL = 58.0   # 57 left the roll and pitch servo bodies 0.15 mm apart at 25 deg (assembly sweep); 58 gives ~1.1
_roll_rise_25 = D.SV_WID / 2 * math.cos(math.radians(25)) + D.SV_TOPFACE * math.sin(math.radians(25))
assert ANKLE_PITCH_TO_ROLL - 36.0 - _roll_rise_25 >= 2.0, "roll servo top edge reaches the pitch servo at 25 deg"
FOOT_PLATE_T = 4.0      # printed sole plate (v5 FOOT_T 6 with a 2 mm pocket)
TPU_SOLE_T = 2.0        # the sole: 2 mm silicone rubber sheet, cut, bonded under the plate
# roll servo lies on the plate top, output axis along +X (horn FORWARD),
# case width (24.72) vertical -> axis centred 12.36 above the plate top
ANKLE_ROLL_ABOVE_PLATE = FOOT_PLATE_T + D.SV_WID / 2                 # 16.36
ANKLE_ROLL_Z = ANKLE_ROLL_ABOVE_PLATE + TPU_SOLE_T                   # 18.36 above ground
ANKLE_PITCH_Z = ANKLE_ROLL_Z + ANKLE_PITCH_TO_ROLL                   # 72.36
KNEE_Z = ANKLE_PITCH_Z + SHIN                                        # 182.36
HIP_PITCH_Z = KNEE_Z + THIGH                                         # 292.36
HIP_ROLL_Z = HIP_PITCH_Z + ROLL_TO_PITCH                             # 342.36
# The yaw carrier (yaw_carrier_v6.py) is v5's with a spacer of YAW_CARRIER_DROP
# between its horn plate and the roll-servo bay: it puts the roll servo and its
# two upper wall screws below the hip-yaw bearing band with a full ACCESS_D
# driver path once the bearing and its housing are on (check_assembly_v6
# --joint access). v5's D.CARRIER_ROLL_AXIS (-40.11) stays as it is: the
# prototype's carrier and the 10-joint training plant mesh it.
YAW_CARRIER_DROP = 5.0
CARRIER_ROLL_AXIS = D.CARRIER_ROLL_AXIS - YAW_CARRIER_DROP           # -45.11, carrier-local (horn face z = 0)
HIP_YAW_Z = HIP_ROLL_Z - CARRIER_ROLL_AXIS                           # yaw horn face
DECK_BOT_Z = HIP_ROLL_Z + D.ROLL_BELOW_DECK_YAW                      # v5 stack...
# ...plus the v7 torso's battery layer (see TORSO) -- DECK_BOT_Z is redefined below.

# joint ranges (PHYSICAL rotations, one leg; the interference sweeps probe
# SIGN NOTE: the assembly rotates every pitch joint about +Y, so a POSITIVE
# knee here is human flexion (shin swings back) while the sim's knee axis is
# -Y and flexion is NEGATIVE there (gen_plant_v6: knee_flex). Hip pitch has
# the same sign in both (negative = thigh forward).
# both extremes with D.SWEEP_BUFFER of air). Hip yaw/roll/pitch and knee are
# v5's measured ROM; the ankle pitch stays +-40 (the shin fork vs the ankle
# link's grip plates is the same pair as the knee); ankle roll +-25 is what
# the roll servo's case sweep allows under the ankle link (above) and 2x
# what the walk uses (12 deg).
ROM = {
    "hip_yaw": (-45.0, 45.0),
    "hip_roll": (-55.0, 55.0),
    "hip_pitch": (-120.0, 90.0),   # -120: the thigh's front wall vs the hip yoke's ROLL flange, held to
                                   # the 0.7 mm rule (with LL_HIP_RELIEF_X0). The get-up needs >= 119
                                   # (getup_search_r5_asdrawn_hip*.txt).
    "knee": (-95.0, 130.0),        # + = flexion (see the sign note); 95 -> 130 with LL_FLEX_CUT + LL_KNEE_POCKET + LL_FOLD_CHAMFER; hard limit ~132
    "ankle_pitch": (-40.0, 40.0),
    "ankle_roll": (-25.0, 25.0),
    "neck": (-90.0, 90.0),
}

# ----------------------------------------------------------------------------
# foot v4 (mirrored pair: foot_L, foot_R)
# ----------------------------------------------------------------------------
# Sole 130 x 84 with its centreline FOOT_Y_OFF OUTBOARD of the ankle roll
# axis: the open-loop walk's failure direction is outward (the swing foot
# lands, the closed chain springs the pelvis outboard), so the margin goes
# there -- 60.5 mm outboard, 23.5 inboard, 37 mm between the feet's inner
# edges. The inboard half is as wide as the feet can be and still clear each
# other at the walk's 3 deg mutual hip-roll adduction (2.7 mm, check_assembly_v6
# interleg); the walk's margin is inboard-limited, ~1 mm per mm of inboard
# sole (Tom, 2026-10-07: docs/design-v6/foot_outline_2026-10-07.md). Foot-local frame: ankle roll axis
# vertical projection at the origin, +X toe, +Y toward the robot's LEFT for
# foot_L (so outboard is +Y on foot_L and -Y on foot_R), z = 0 at the PLATE
# bottom (the TPU sole hangs TPU_SOLE_T below).
FOOT_L_LEN = 130.0
FOOT_TOE = 75.0         # ankle axis -> toe edge
FOOT_HEEL = FOOT_L_LEN - FOOT_TOE                                    # 55
FOOT_W = 84.0
FOOT_Y_OFF = 18.5       # sole centreline outboard of the roll axis
FOOT_IN = FOOT_W / 2 - FOOT_Y_OFF                                    # 23.5 inboard half
FOOT_OUT = FOOT_W / 2 + FOOT_Y_OFF                                   # 60.5 outboard half
FOOT_CORNER_R = 14.0
FOOT_INNER_GAP = HIP_SEP - 2 * FOOT_IN                               # 37
# roll servo placement: output (horn) end FORWARD (+X), case length along Y
# with the CABLE END OUTBOARD -- the case spans y -10.11..+35.11 (foot_L,
# outboard = +y) and sits on the plate top. Its horn disc face is at
# x = +SV_HORN_FACE, the idler disc face at x = SV_IDLER_FACE (-16.80); the
# ankle link's tines bolt to those two discs from the front and the rear.
FOOT_SV_LEN_IN = D.SV_AXIS_FROM_OUT_END      # 10.11 inboard of the axis
FOOT_SV_LEN_OUT = D.SV_AXIS_FROM_REAR        # 35.11 outboard (cable end)
assert FOOT_SV_LEN_OUT + D.WALL + 2.0 <= FOOT_OUT, "roll servo cable end runs off the sole"
assert FOOT_SV_LEN_IN + D.WALL <= FOOT_IN, "roll servo output end runs off the inboard edge"
# retention: the case's mounting holes live on the horn-side (+x, rows 8.30
# and 29.00 along the length) and idler-side (-x, rows 8.30 and 32.75)
# faces; along the length is +y here (outboard), lateral +-10.25 is +-z about
# the axis. Tabs stand fore and aft of the case at the FAR rows only
# (y +29.00 / +32.75): the near row's upper screw sits inside the tine pads'
# O20 sweep. 2 screws per tab (z = 12.36 +- 10.25 above the plate top), M2.5
# flat-head self-tappers, countersunk on the tab's outer face (the tine sweeps
# D.GRIP_SEAT_CLR + ~0.7 outside it, exactly the v5 foot-tab / shin-fork pair).
FOOT_TAB_ROW_HORN = D.CASE_HOLES_TOP[1]      # 29.00 (front tab)
FOOT_TAB_ROW_IDLER = D.CASE_HOLES_BOT[1]     # 32.75 (rear tab)
FOOT_TAB_HW = 5.5                             # tab half-length along y
FOOT_TAB_T = D.FOOT_WALL_T                    # 2.4, LOCKED like v5 (tine clearance)
FOOT_TAB_H = 26.0                             # above the plate top (covers z 22.61 + head)
FOOT_SCREW_Z = tuple(FOOT_PLATE_T + D.SV_WID / 2 + s * D.CASE_HOLE_LAT for s in (-1, 1))  # (6.11, 26.61) above plate bottom
# front (horn side) tab seats on the case face at +SV_TOPFACE; rear (idler
# side) tab seats on the REAL idler face (SV_IDLER_CASE_FACE), like v5's foot
FOOT_TAB_FRONT_X = (D.SV_TOPFACE + D.GRIP_SEAT_CLR, D.SV_TOPFACE + D.GRIP_SEAT_CLR + FOOT_TAB_T)   # 17.50..19.90
FOOT_TAB_REAR_X = (D.SV_IDLER_CASE_FACE - D.GRIP_SEAT_CLR - FOOT_TAB_T, D.SV_IDLER_CASE_FACE - D.GRIP_SEAT_CLR)  # -17.30..-14.90
# bracing: a tab alone is a thin plate standing 26 mm straight up off the
# plate, and printed sole-down it bends fore/aft across its own layer lines
# at the root -- the way printed tabs break off. Each tab carries two
# buttress fins on its OUTER face (the case is against the inner one), one at
# each end, with the screw column between them open to a D.ACCESS_D driver.
# The inboard fin stays inside the tab's own y-span: the ankle link is cut
# clear of the tab's inboard face at full roll (ankle_link._tab_keepout), so
# nothing may stand further inboard than it. The outboard fin has no link
# beside it and runs FOOT_FIN_T past the channel, 1 mm past the tab's end.
# The rear tine's outboard corner sweeps down over the rear tab's INBOARD
# top corner at roll +20..+25, so that corner is chamfered and the fin at
# that end stops lower.
FOOT_FIN_T = 3.0                              # outboard fin, along y
FOOT_FIN_RUN = 16.0                           # base run along x, out from the tab's outer face
FOOT_FIN_GAP_HW = D.ACCESS_D / 2              # 3.5: the driver channel between a tab's fins
FOOT_FIN_IN_T = FOOT_TAB_HW - FOOT_FIN_GAP_HW  # 2.0: inboard fin, inside the tab's span
FOOT_FIN_REAR_IN_H = 20.0                     # the rear tab's inboard fin, above the plate top
FOOT_TAB_REAR_CHAMFER = 4.0                   # 45 deg off the rear tab's inboard top corner
assert FOOT_FIN_GAP_HW >= D.CASE_CS_D / 2 + 0.5, "fins crowd the tab screws' countersinks"
assert FOOT_FIN_IN_T >= 2.0, "inboard fin thinner than 5 perimeters"
# near-row bosses (the v5 foot's front retention bosses): the tabs hold the
# case only at its far hole rows, 29 / 32.75 out along the length, which
# leaves the output end -- the end the ankle link loads -- levering off them.
# A short boss on each case face takes the NEAR row (8.30 from the axis, both
# faces), LOW hole only (z 6.11): the high one sits in the tine pads' sweep.
# Each boss seats on its own case face (horn 17.50, idler -14.90, like the
# tabs), stays below the discs (an arc about the roll axis keeps it off the
# O19.2 horn disc and, on the idler side, where it reaches 0.5 mm into the
# rear tine's band, off the O20 pad with D.SWEEP_BUFFER), and on the idler
# side stops short of the connector trench (D.SV_CONN_L, 11.75..16.35).
FOOT_NEAR_ROW = D.CASE_HOLES_TOP[0]           # 8.30 on the horn face ...
assert D.CASE_HOLES_BOT[0] == FOOT_NEAR_ROW   # ... and on the idler face
FOOT_NEAR_SCREW_Z = FOOT_SCREW_Z[0]           # 6.11 above the plate bottom
FOOT_NEAR_BOSS_HW = 4.5                       # along y, either side of the row
FOOT_NEAR_BOSS_TOP = 9.6                      # above the plate bottom (v5: >= 9.11 carries the csk mouth)
FOOT_NEAR_BOSS_IDLER_Y1 = D.SV_CONN_L[0] - 0.15                     # 11.60
FOOT_ROTOR_CLEAR_R = D.SV_HORN_D / 2 + 0.7                          # 10.30
FOOT_PAD_CLEAR_R = D.PAD_D / 2 + D.SWEEP_BUFFER                     # 10.50
assert FOOT_NEAR_SCREW_Z + D.CASE_CS_D / 2 + 0.5 <= FOOT_NEAR_BOSS_TOP, "near boss too low for its countersink"
assert FOOT_NEAR_ROW + D.CASE_CS_D / 2 + 0.5 <= FOOT_NEAR_BOSS_IDLER_Y1, "idler near boss too short for its countersink"
# an end stop on the INBOARD end of the case (y = -10.11 - FIT) and a low
# cradle rail either side of the case bottom keep it located; the outboard
# (cable) end is open for the lead, which exits the idler-side face ports
# (D.SV_CONN_L along the length -> y +11.75..+16.35, on the -x face) and runs
# aft and up the ankle link's raceway.
FOOT_CRADLE_H = 6.0                           # rails beside the case, above the plate
FOOT_TPU_POCKET = 0.0                         # the sole sticks to the FLAT underside (v5 lesson)
# the tine pads (O20 on the discs) dip below the plate top by 10 - 16.36 -> no,
# they clear it: pad bottom = 16.36 - 10 = 6.36 above the plate bottom, 2.36
# above the plate top. No relief slots needed (v5 needed them at 16.36-12).
assert ANKLE_ROLL_ABOVE_PLATE - D.PAD_D / 2 > FOOT_PLATE_T + 1.0, "tine pads would cut the sole"

# ----------------------------------------------------------------------------
# ankle link (qty 2): grips the ankle-PITCH servo case (hanging, horn +Y),
# forks in X down to the roll servo's horn (+X) and idler (-X) discs
# ----------------------------------------------------------------------------
# Local frame: pitch axis == Y axis through the origin; roll axis == X axis
# at z = -ANKLE_PITCH_TO_ROLL. The grip plates (horn +y, idler -y, rib and
# platform detents, csk M2.5 grip screws) and the back web are leg_link_v6's,
# idler plate square at LL_IDLER_PLATE_TOP. The fork: two tines across X,
# front tine inner face on the horn disc face (x = SV_HORN_FACE), rear tine
# inner face on the idler disc face (x = SV_IDLER_FACE) -- a 37.25 grip span,
# like every joint -- each ending in an O20 pad with the O14 BCD and the
# centre relief.
#
# The roll servo's case, swept through the ankle-roll ROM in both mounting
# orientations (same part both legs, mirrored feet), reaches z -37.0 under the
# idler plate and -35.8 under the horn plate; the pitch servo's case bottom is
# at -35.11. Beside the case there is no room to join the plates to anything
# below them, so the link is a box around the servo's base: web, both plates
# and a front wall (the front tine carried up across the full width), from
# GRIP_BOT to LL_IDLER_PLATE_TOP, on a floor. The rear tine hangs from the
# floor behind the web.
AL_DROP = ANKLE_PITCH_TO_ROLL
AL_TINE_T = D.PLATE                           # 3.0
AL_TINE_FRONT_X = (D.SV_HORN_FACE, D.SV_HORN_FACE + AL_TINE_T)      # 20.45..23.45
AL_TINE_REAR_X = (D.SV_IDLER_FACE - AL_TINE_T, D.SV_IDLER_FACE)     # -19.80..-16.80
AL_TINE_W = 24.0                              # tine width along y at the pad
# floor under the pitch servo's case, rear tine to front wall. Its +y edge
# stops at 14: further out the roll sweep thins it below 1.4 mm (it reaches
# -36 at |y| 16.9). Its -y edge runs under the idler plate.
AL_FLOOR_Z = (D.GRIP_BOT - D.WALL - 0.6, D.GRIP_BOT)               # -39.2..-36.0
AL_FLOOR_Y = (-15.5, 14.0)
# each tine widens 45 deg from AL_TINE_W to +-AL_SHOULDER_Y at the floor:
# inside the foot's front retention tab, whose inner-top edge swings in to
# |y| 15.5, z -35.7 at full roll (ankle_link._tab_keepout).
AL_SHOULDER_Y = 14.5
# roll servo case top under the link at rest: -AL_DROP + SV_WID/2 = -45.64
assert -AL_FLOOR_Z[0] < AL_DROP - D.SV_WID / 2 - 2.0, "ankle link floor hits the roll servo"

# ----------------------------------------------------------------------------
# leg link v6 (qty 4): thigh AND shin, LINK_DROP 110, open-front U, end walls
# ----------------------------------------------------------------------------
# Everything about the grip channel and the fork pads is leg_link's. The
# section is v5's open U (back web + two side walls). An open U twists about
# its web, so two END WALLS tie the side walls together at the ends of the
# open span: plates in the X-Y plane, web to the tines' front edge (x 12),
# tine to tine. The part prints on its back (web face on the bed), so the web,
# the side walls and both end walls rise off the bed and nothing spans the
# open front.
LL_DROP = LINK_DROP
LL_WEB_END = -(LL_DROP - 32.0)                # v5's WEB_END rule: 32 above the lower axis
LL_CABLE_WINDOW_Z = (-48.0, -37.0)            # v5 (upper-anchored: the lead leaves the case bottom)
LL_WALL_T = 2.4                               # end walls: the web's thickness
# TOP wall: 2 mm below the cable window, where v5's single cross brace sat --
# the servo lead leaves through the web above it.
LL_TOP_WALL_Z = (LL_CABLE_WINDOW_Z[0] - 2.0 - LL_WALL_T, LL_CABLE_WINDOW_Z[0] - 2.0)
# BOTTOM wall: where the web ends and the fork begins. It cannot sit lower: at
# deep knee flexion the shin's web swings up inside the thigh's fork to ~33 mm
# above the knee axis, all across the channel.
LL_BOT_WALL_Z = (LL_WEB_END + 2.0, LL_WEB_END + 2.0 + LL_WALL_T)
# HIP-FLEXION RELIEF (2026-09-24, docs/archive/hip-yoke-single-print.md section 6 item 1).
# At deep hip flexion the roll flange's front-bottom edge meets the grip
# plates' front strip just above the jog blocks, 0.54 mm forward of the servo
# case face (SV_WID/2 + FIT = 12.66), so that sliver locates nothing.
# Everything forward of LL_HIP_RELIEF_X0 is trimmed for LL_HIP_RELIEF_UP above
# the jog blocks' bottom.
LL_HIP_RELIEF_X0 = D.SV_WID / 2 + D.FIT + 0.24      # 12.90: 0.24 clear of the case's fit
LL_HIP_RELIEF_UP = 3.0
# DEEP-FLEXION relief (2026-09-14, Tom: "we could probably bend the existing
# knees further ... with slight modifications of the leg links"): past ~100
# deg the only contact is the SHIN's rear-top corner in the idler tine band
# (web top + the idler grip plate's outer skin, which sits 0.5 mm outboard of
# the tine's inner face) sweeping into the THIGH's idler tine above the knee
# axis. LL_FLEX_CUT is the outline (x, z in the link frame) of what that tine
# sweeps through on the corner up to 131 deg, offset 0.6 mm; its rear and top
# vertices sit outside the part. ~132 deg is the hard limit where the shin's
# web and the knee servo case meet the thigh's web end full-width. Same part
# serves the thigh, where the identical corner faces the pitch yoke at hip
# extension (removing material only helps there).
LL_FLEX_CUT = ((-16.16, -15.0), (-16.16, -29.0), (-8.1, -22.15), (8.1, -15.0))
# KNEE POCKET: past 122 deg of knee flexion that shin corner, trimmed by
# LL_FLEX_CUT as far as the lower idler grip screw allows, still sweeps into
# the THIGH's idler slab, 20.7-31.0 mm above the knee axis and up to 3.9 mm
# off the web face. The slab gives way there: a pocket the full slab depth (to
# FORK_NARROW_X), 0.6 mm clear of the swept corner, with ends sloped
# LL_KNEE_POCKET_RAMP (rise off the bed per mm along z: steeper than 45 deg)
# so the web-down print bridges only its 6.6 mm roof. LL_KNEE_POCKET_Z is its
# extent on the web face, mm above the lower axis.
LL_KNEE_POCKET_Z = (20.0, 33.8)
LL_KNEE_POCKET_RAMP = 1.3
# The idler grip plate stops 5 mm above its screws' countersinks, square
# across (Tom, 2026-10-06). Above the screws it is only the ~1 mm outer wall
# over the idler-platform detent; LL_FLEX_CUT still trims its rear corner.
LL_IDLER_PLATE_TOP = -D.CASE_HOLES_BOT[1] + D.CASE_CS_D / 2 + 5.0     # -25.05
# The fold limit after LL_FLEX_CUT is 131 deg: the two links' REAR faces
# meet -- the shin's jog-block rear-top corner (x web_x0, z -33, r 36.6
# about the knee) lands on the thigh's rear face 33 mm above the knee (the
# web end; the horn slab's face in the horn band). Two 45 deg corner chamfers
# buy the last 2 deg + buffer: the web end's outer-bottom corner (its whole
# width) and the jog block's rear-top corner (horn band only, y > the web's
# upper limit so the web is not notched).
LL_FOLD_CHAMFER = 3.0
# anchor classification for anyone porting v5's constants: UPPER-anchored
# (unchanged): GRIP_*, jog -36.5..-33, cable window, rib/platform detents.
# LOWER-anchored (shift by LL_DROP - 90 = +20 down): -92 -> -112, -70 -> -90,
# -54 -> -74, FORK_WIDE_Z -50 -> -70, WEB_END -58 -> -78, BRACE_Z -> box bottom.

# ----------------------------------------------------------------------------
# torso v7: pelvis (one print) + deck + neck + head
# ----------------------------------------------------------------------------
# Pelvis-local frame as v5: deck TOP at z = 0, prints deck-top-down. The
# housing keeps v5's yaw cells (plan geometry unchanged, at y = +-HIP_SEP/2)
# and grows UP by a BATTERY LAYER between the cell tops and the deck: the
# pack lies TRANSVERSE (across y) above the cells, low and central. The two
# boards stand vertical on the housing walls: General Driver on the FRONT
# wall (65 x 65, bus edge up, its v5 recess pattern), Pi 4B on the AFT wall
# (85 across, 56 tall, USB/Ethernet edge to +y through a side window,
# USB-C / HDMI / camera edge UP under the deck). The neck STS3215 sits ON the
# deck, horn up; the head is a carrier on its horn.
BATT_LAYER = 31.0                             # cell tops -> deck bottom
YAW_BOX_DEPTH = D.YAW_BOX_DEPTH               # 36, cell wall below the cell top
DECK_T = D.DECK_T                             # 5
CELL_TOP_Z = -DECK_T - BATT_LAYER             # -36.0 (v5: -5.0)
YAW_BOX_BOT_Z = CELL_TOP_Z - YAW_BOX_DEPTH    # -72.0 (v5: -41.0)
YAW_HORN_FACE_Z = YAW_BOX_BOT_Z - D.YAW_BOX_CARRIER_GAP               # -73.80
TORSO_FLOOR_Z = YAW_HORN_FACE_Z + 1.0         # nothing torso-side below this
DECK_BOT_Z = HIP_YAW_Z - YAW_HORN_FACE_Z - DECK_T                     # world z of the deck bottom
DECK_TOP_Z = DECK_BOT_Z + DECK_T

# ----------------------------------------------------------------------------
# hip-yaw bearing: a 6810-2RS (nominal 50 x 65 x 7; as delivered 50.0 x 65 x
# 7, below) between the yaw carrier's round
# hub and a recess in the bearing housing screwed under the pelvis
# (yaw_bearing_housing.py; docs/design-v6/study-yaw-bearing.md, option A; #75). Without it the yaw servo's horn and its 4 horn screws are
# the only connection between the carrier (the whole leg, a 0.335 m lever)
# and the pelvis, and the thrust (~15 N single-support) and roll moment
# (~0.65 N-m) all go through the servo's output shaft.
#
# The bearing band is the top of the carrier, from the horn face (carrier z =
# 0) down the bearing's own width. In it the carrier holds its horn plate
# (z 0..-3) and the top of the bay walls (the spacer, YAW_CARRIER_DROP); the
# roll servo starts below it (YAW_ROLL_CASE_TOP_Z). The hub wraps the walls'
# rectangular footprint (corners 25.12 from the yaw axis, trimmed 0.13 to the
# hub) and keeps the bay's open interior, which the horn screws are driven
# through; the bore is the smallest class (45: 6709/6809, 50: 6710/6810, 55:
# 6711/6811) whose hub leaves a 1.5 mm wall around that interior's corners:
YAW_BAY_VOID_CORNER_R = math.hypot(D.SV_TOPFACE, D.SV_WID / 2 + D.BAY_CHEEK_GAP)   # 21.48
# The bearings in hand (generic 6810-2RS, USA Bearings & Belts), caliper
# measurements on arrival 2026-10-13/14 (Tom); nominal 50 / 65 / 7:
YAW_BRG_ID = 50.0             # bore (re-measured 2026-10-14; the first reading was 49.9)
YAW_BRG_OD = 65.0             # OD (6710-2RS is 62 mm, but its C0 varies
                              # 2.6-3.1 kN across sources; either is overkill here)
YAW_BRG_W = 7.0               # width, along the axis
YAW_BRG_D1 = 54.6             # inner ring's OD at the seal, its shoulder (SKF: 54.67)
YAW_BRG_D2 = 62.0             # outer ring's ID at the seal, its shoulder (SKF: 61.8)
YAW_BRG_MASS_G = 50.0         # weighed (SKF: 53)
# Not measured -- SKF 61810-2RS1 product data (SKF-generated sheet,
# https://docs.rs-online.com/f06f/A700000007138802.pdf): the abutment limit
# Da max, r1,2 min and the ratings.
YAW_BRG_DA_MAX = 63.0         # largest abutment diameter on the outer ring face
YAW_BRG_R_MIN = 0.3           # ring chamfer
YAW_BRG_C_KN = 6.76
YAW_BRG_C0_KN = 6.8
YAW_BRG_BOSS_OD = YAW_BRG_ID + 0.08           # 50.08 as printed, +0.08 interference on the inner race
YAW_BRG_BOSS_R = YAW_BRG_BOSS_OD / 2          # 25.04
# The hub prints undersize, and the allowance is set by test prints (Tom,
# calipers and the bearing in hand). Modelled at 49.98, the hub came out
# about 0.5 mm under and would not stay in the bearing, though its STL (a
# 126-gon, 49.96 across the flats) and its sliced outer wall (path r 24.78 +
# half the 0.42 line: 49.98) were on size: the printer loses it (PETG on the
# AD5M). Modelled 0.5 over (50.58), it went into the bearing, but only with
# great difficulty (2026-10-15). 0.4 is 0.1 under that: a step a caliper can
# see. The slicer resolves 0.012 mm (resolution), and the print scatters more
# than that. Modelled 0.4 over (50.48), it went in slightly more easily, with a
# clamp (2026-10-15): the fit in use.
YAW_BRG_BOSS_PRINT_ALLOW = 0.4                # on diameter
YAW_BRG_BOSS_MODEL_R = (YAW_BRG_BOSS_OD + YAW_BRG_BOSS_PRINT_ALLOW) / 2   # 25.24, the hub as modelled
YAW_BRG_BOSS_H = YAW_BRG_W                    # 7.0, full bore engagement: the band IS carrier z [-7, 0]
assert YAW_BRG_BOSS_R - YAW_BAY_VOID_CORNER_R >= 1.5, \
    "hub must keep a 1.5 mm wall around the bay interior's corners (within the band)"
_bore45_r = (45.0 + 0.08) / 2
assert _bore45_r - YAW_BAY_VOID_CORNER_R < 1.5, \
    "45 mm bore is supposed to FAIL this margin (negative control) -- re-check the 50 mm pick if this trips"
YAW_BRG_RECESS_ID = YAW_BRG_OD - 0.04         # 64.96, -0.04 interference on the outer race
YAW_BRG_RECESS_R = YAW_BRG_RECESS_ID / 2      # 32.48
# the race split at the ring shoulders: the inner race (turning) out to d1/2,
# the outer race (fixed) in from D2/2. The housing shoulder must bear on the
# outer ring face only -- outside D2 (the seal), inside Da max -- and keep off
# the inner race; the carrier must keep off the outer race.
YAW_BRG_INNER_RING_R = YAW_BRG_D1 / 2         # 27.3
YAW_BRG_OUTER_RING_R = YAW_BRG_D2 / 2         # 31.0
YAW_BRG_SHOULDER_LAND = 1.2                   # the ledge that stops the outer race's top face
YAW_BRG_SHOULDER_ID = YAW_BRG_OD - 2 * YAW_BRG_SHOULDER_LAND   # 62.6 (r 31.3): 0.3 outside the seal edge
assert YAW_BRG_D2 < YAW_BRG_SHOULDER_ID <= YAW_BRG_DA_MAX, \
    "the housing shoulder must bear on the outer ring face: outside D2 (the seal), inside Da max"
YAW_BRG_SKIRT_OD = YAW_BRG_OD + 6.0           # 71.0, ~3 mm wall around the recess (yaw_bearing_housing.py)
YAW_BRG_BAND_Z = (-YAW_BRG_BOSS_H, 0.0)       # carrier-local
YAW_ROLL_CASE_TOP_Z = CARRIER_ROLL_AXIS + D.SV_AXIS_FROM_REAR        # -10.00, carrier-local
assert YAW_ROLL_CASE_TOP_Z < YAW_BRG_BAND_Z[0], "the roll servo's case must start below the bearing band"
# roll-servo retention screw rows (carrier-local, the upper row of each wall):
# a driver on either must pass under the band (and the housing skirt hanging
# 0.5 mm below it) with ~1 mm to spare
YAW_ROLL_SCREW_ROWS_Z = (CARRIER_ROLL_AXIS + D.CASE_HOLES_TOP[1],
                         CARRIER_ROLL_AXIS + D.CASE_HOLES_BOT[1])    # -16.11, -12.36
assert max(YAW_ROLL_SCREW_ROWS_Z) + D.ACCESS_D / 2 <= YAW_BRG_BAND_Z[0] - 0.5 - 1.0, \
    "the upper roll-servo wall screws need a driver path under the bearing band and housing"
# the carrier's LIP, a ring under the band: its top face stops the inner
# race's bottom face, so the carrier goes up into the bearing until it seats,
# and the leg's upward thrust reaches the inner race on a face (the housing
# shoulder takes it off the outer race's top face). Its reach off the hub as
# modelled (0.90) stays under what a ledge prints with no support, horn plate
# on the bed (cad/common/check_printability.py LEDGE_OK, 1.2); it stays inside d1
# (the seal), and is thin enough for the upper idler-side roll-screw driver to
# pass under. It carries no print allowance: printed as small as the hub
# would, it still reaches 0.6 past the bore chamfer.
YAW_CARRIER_LIP_R = YAW_BRG_BOSS_R + 1.1                                       # 26.14
YAW_CARRIER_LIP_T = 1.2
YAW_CARRIER_LIP_Z = (YAW_BRG_BAND_Z[0] - YAW_CARRIER_LIP_T, YAW_BRG_BAND_Z[0])  # -8.2..-7.0, carrier-local
assert YAW_BRG_ID / 2 + YAW_BRG_R_MIN < YAW_CARRIER_LIP_R <= YAW_BRG_INNER_RING_R - 1.0, \
    "the lip must bear on the inner ring face past its bore chamfer and keep 1 mm inside the seal (d1)"
assert max(YAW_ROLL_SCREW_ROWS_Z) + D.ACCESS_D / 2 <= YAW_CARRIER_LIP_Z[0] - 0.5, \
    "the upper roll-servo wall screws need a driver path under the lip"
# pelvis-local: the recess ends flush at the horn face, and the housing's
# shoulder fills the existing 1.8 mm gap up to the cell-tube rim
# (D.YAW_BOX_CARRIER_GAP), against which the housing is screwed
YAW_BRG_RECESS_Z = (YAW_HORN_FACE_Z - YAW_BRG_W, YAW_HORN_FACE_Z)   # -80.80..-73.80
YAW_BRG_SHOULDER_Z = (YAW_BRG_RECESS_Z[1], YAW_BOX_BOT_Z)           # -73.80..-72.0
assert YAW_BRG_SHOULDER_Z[1] == YAW_BOX_BOT_Z, \
    "the housing must hang from the cell-tube rim it screws to"

# housing plan: TWO prints and two covers (cad/v6/torso_v8.py, Tom 2026-10-14).
# The PELVIS is the yaw cell block alone (both cells, their ceiling, the bearing
# housing's pilots), printed ceiling-down; the TORSO wraps it -- deck, outer
# skins, the battery layer above the cells, the board stack forward and the
# power board aft -- printed deck-down. Each prints off its own flat face, so
# neither has a ceiling over a void. The pelvis goes up into the torso from
# below, stops on ledges under the battery floor, snaps in and is glued.
PELVIS_X = (D.YAW_BOX_X_REAR, D.YAW_BOX_X_FRONT)                      # -38.01..+13.01 (v5's cell block)
CELL_X = PELVIS_X
PELVIS_HW = HIP_SEP / 2 + D.YAW_BOX_HW_OUT                            # 57.26 the cell walls' outer faces
HOUSING_CHAN_HW = HIP_SEP / 2 - D.YAW_BOX_HW_OUT                      # 26.74 centre channel half width
TORSO_FIT = 0.2                               # pelvis in the torso: air per face
TORSO_BOT_Z = YAW_BOX_BOT_Z + 0.5             # -71.5: the torso stops 0.5 over the bearing housing
TORSO_IN_HW = PELVIS_HW + TORSO_FIT           # 57.46 skins' inner face
# the skins taper ~1 deg toward the bottom: full WALL thick there, HOUSING_HW
# (the deck's edge, which the girdle is built against) at the deck
HOUSING_HW = PELVIS_HW + 4.0                  # 61.26 outer half width at the deck
HOUSING_BOT_HW = TORSO_IN_HW + D.WALL         # 60.06 outer half width at the bottom
# the torso's two inner walls, either side of the pelvis: the boards stand off them
FWD_WALL_X = (PELVIS_X[1] + TORSO_FIT, PELVIS_X[1] + TORSO_FIT + D.WALL)   # +13.21..+15.81
AFT_WALL_X = (PELVIS_X[0] - TORSO_FIT - D.WALL, PELVIS_X[0] - TORSO_FIT)   # -40.81..-38.21
COVER_T = D.WALL
# --- FRONT BAY: the Pi 4B with the General Driver plugged onto it as a HAT
# (Tom, 2026-10-14: the controller next to the Pi, the Pi near the camera's
# ribbon). Both boards vertical, across the robot, installed from the front
# behind a screwed cover (front_cover_v8).
# The Pi: solder side on four standoff bosses off the front inner wall, parts
# forward; its 40-pin header DOWN, so its camera (CSI), USB-C and HDMI edge is
# up under the deck; its USB/Ethernet end at +y.
PI_OUTLINE = (85.0, 56.0)                     # across (y), tall (z)
PI_HOLES = (58.0, 49.0)                       # across, tall
PI_HOLE_INSET = 3.5                           # from the non-USB end and from both long edges
PI_HOLE_D = 2.7                               # M2.5 clearance
PI_PCB_T = 1.5
PI_COMP_TOP = 16.0                            # the USB/Ethernet stack, off the PCB's parts face
PI_COMP_BOT = 2.5                             # solder side
PI_USB_PROUD = 2.0                            # the jacks overhang the board's USB end
PI_UNDER_HAT = 10.0                           # parts under the HAT (low-profile heatsink, no fan)
PI_STANDOFF = 4.0                             # wall face .. solder side
PI_PCB_X0 = FWD_WALL_X[1] + PI_STANDOFF       # +19.81 solder (wall-side) face
PI_PCB_X1 = PI_PCB_X0 + PI_PCB_T              # +21.31 parts face
PI_COMP_X = PI_PCB_X1 + PI_COMP_TOP           # +37.31 the USB/Ethernet stack's reach
# The General Driver is HAT-format: 65.01 x 56.01 on the Pi's own 58 x 49 hole
# grid, its 2 x 20 sockets on its underside (docs/datasheets/general-driver/,
# the connector diagram's [23]/[24]); its "inner 40PIN header" takes the host
# directly (Waveshare). Over the Pi it covers the Pi's non-USB end. Its
# side-entry connectors -- the XH power inlet and both USB-C (D.BOARD_GD_U_*,
# its service edge) -- face +y, the same way as the Pi's USB/Ethernet end, so
# at the stock stacking height (about 11 mm, NOT measured) their plugs would
# hit the Pi's 16 mm jacks. A 2 x 20 riser lifts it to HAT_GAP: the riser's
# part and height are OPEN -- measure the stack before printing.
HAT_GAP = 17.0                                # Pi parts face .. GD underside
GD_PCB_X0 = PI_PCB_X1 + HAT_GAP               # +38.31 GD underside (sockets)
GD_PCB_X1 = GD_PCB_X0 + D.BR_PCB_T            # +39.94 GD parts face
GD_UNDER = 2.5                                # parts on the GD's underside (the microSD slot, ICs)
GD_COMP_X = GD_PCB_X1 + D.BOARD_GD_COMP       # +48.94 tallest component
GD_FRONT_X = GD_COMP_X + D.BR_RIM_PROUD       # +50.74 the front cover's inner face
USBC_SHELL_H = 3.2                            # receptacle shell height off the GD's parts face
assert GD_PCB_X1 + USBC_SHELL_H / 2 - D.USBC_PLUG[1] / 2 >= PI_COMP_X + 0.5, \
    "the General Driver's USB-C plugs must pass over the Pi's USB/Ethernet jacks"
assert GD_PCB_X1 >= PI_COMP_X + 0.5, "the XH inlet plug must pass over the Pi's jacks"
assert GD_PCB_X0 - GD_UNDER >= PI_PCB_X1 + PI_UNDER_HAT, "the Pi's parts must fit under the HAT"
GD_Y = (-D.BOARD_GD_OUTLINE[0] / 2, D.BOARD_GD_OUTLINE[0] / 2)       # -32.5..+32.5
GD_BOT_Z = TORSO_BOT_Z                        # -71.5
GD_TOP_Z = GD_BOT_Z + D.BOARD_GD_OUTLINE[1]   # -15.49 -- below the deck
GD_SCREW_ROWS_Z = (GD_BOT_Z + D.BOARD_GD_HOLE_INSET,
                   GD_BOT_Z + D.BOARD_GD_HOLE_INSET + D.BOARD_GD_HOLES[1])
assert GD_TOP_Z < -DECK_T, "General Driver must be fully under the deck"
# the Pi's holes ARE the GD's: its non-USB end lines up with the GD's -y edge
PI_SCREW_Y = (-D.BOARD_GD_HOLES[0] / 2, D.BOARD_GD_HOLES[0] / 2)     # +-29
PI_SCREW_Z = GD_SCREW_ROWS_Z
PI_Y = (PI_SCREW_Y[0] - PI_HOLE_INSET, PI_SCREW_Y[0] - PI_HOLE_INSET + PI_OUTLINE[0])   # -32.5..+52.5
PI_BOT_Z = PI_SCREW_Z[0] - PI_HOLE_INSET      # -71.5 board bottom edge (40-pin header edge)
PI_TOP_Z = PI_BOT_Z + PI_OUTLINE[1]           # -15.5 board top edge (USB-C / HDMI / CSI edge)
PI_CZ = PI_BOT_Z + PI_OUTLINE[1] / 2
PI_PORT_EDGE_SIGN = +1                        # USB/Ethernet stack faces +y (side window)
assert PI_TOP_Z < -DECK_T, "Pi 4B must be fully under the deck"
assert PI_Y[1] + PI_USB_PROUD < TORSO_IN_HW, "Pi 4B does not fit across the torso"
assert PI_BOT_Z >= TORSO_BOT_Z - 0.01, "Pi 4B hangs below the torso"
HOUSING_FRONT_X = GD_FRONT_X + COVER_T        # +53.34 outer
# --- AFT BAY: the power board, POWER LITE (pcb/power-lite, PR #209; Tom
# 2026-11-02): 97 x 64.5 x 1.6, two layers, every part through-hole on the top
# side, four M2.5 holes (2.7) 3.2 in from the corners. Boards mount on M2.5
# machine screws and standoffs into M2.5 heat-set inserts, the holes used as
# made (Tom, 2026-11-18). Vertical, right behind the pelvis and so beside the
# pack (Tom, 2026-10-14), parts facing aft, on four 6 mm standoff bosses off
# the aft inner wall, each with an M2.5 heat-set insert; its THT leads stand <= 2.5 mm
# below it, clear of the bearing housing's rear lugs (x >= -43.3). Seen from
# the parts side (from aft) its left edge is at +y: J1, the pack's XT60, mates
# along the board out of that edge, so the board sits hard to -y and the
# pack's lead comes through the aft wall's +y window and loops into the plug in
# the room beside that edge. The servo headers J4-J8 are on its -y edge, J3,
# J11 and J12 along its bottom edge, and the relay K1 (the tallest part) and
# the fuses F1/F2 in its upper middle. Its BMS (below) is wired to its W pads
# and rides a bracket over the board's +y part, beside the fuses; the cover is
# a cap deep enough for K1 (#213).
PWRB_OUTLINE = (97.0, 64.5)                   # across (y), tall (z)
PWRB_HOLE_INSET = 3.2
PWRB_HOLE_D = 2.7                             # M2.5, as made
PWRB_BOSS_R = 3.9                             # its bosses round the inserts (D.HEATSET_M25_D): 2.1 of wall
PWRB_T = 1.6
PWRB_UNDER = 2.5                              # THT leads below the board
PWRB_STANDOFF = 6.0                           # wall face .. solder side
PWRB_WALL_X = AFT_WALL_X                      # its standoffs grow off the aft inner wall
PWRB_PCB_X1 = PWRB_WALL_X[0] - PWRB_STANDOFF  # -46.81 solder face
PWRB_PCB_X0 = PWRB_PCB_X1 - PWRB_T            # -48.41 parts face
PWRB_Y = (-(TORSO_IN_HW - 0.5), -(TORSO_IN_HW - 0.5) + PWRB_OUTLINE[0])   # -56.96..+40.04
PWRB_TOP_Z = -DECK_T - 0.5                    # -5.5
PWRB_BOT_Z = PWRB_TOP_Z - PWRB_OUTLINE[1]     # -70.0
assert PWRB_BOT_Z >= TORSO_BOT_Z, "power board hangs below the torso"
PWRB_HOLES_YZ = [(y, z) for y in (PWRB_Y[0] + PWRB_HOLE_INSET, PWRB_Y[1] - PWRB_HOLE_INSET)
                 for z in (PWRB_BOT_Z + PWRB_HOLE_INSET, PWRB_TOP_Z - PWRB_HOLE_INSET)]
# room beside the board's +y edge for the pack's XT60 plug and the loop of its lead
PWRB_XT60_ROOM = TORSO_IN_HW - PWRB_Y[1]      # 17.42


def pwrb_yz(bx, by):
    """Board coords (power-lite.kicad_pcb: origin at the top-left corner seen
    from the parts side, bx right, by down) -> pelvis-local (y, z)."""
    return PWRB_Y[1] - bx, PWRB_TOP_Z - by


# Its parts above the resistors' 2.5 mm, from power-lite.kicad_pcb (PR #209)
# and its STEP (kicad-cli pcb export step, 2026-11-03): (ref, bx0, bx1, by0,
# by1, height off the parts face; a plug's mated height where one mates).
# Heights from the makers' drawings: Amass XT60PW (8.4), JST XH and PH (9.8 and
# 8.0 mated), Keystone K75 p.48 (the 3568 holder, 7.37), TE V23134 F7 (the
# relay cover, 25.2 max, on 1.5 standoffs), Littelfuse MINI (16.3 overall: the
# bound, blade tips on the board), Panasonic EEU-FR (10 x 20, +2 as before).
# The Molex 22-03-5035 + 5264 mated height is NOT verified (15 assumed).
PWRB_PARTS = (
    ("J1", -0.25, 17.95, 7.65, 23.15, 8.4),
    ("J2", 1.65, 7.40, 33.55, 45.95, 9.8),        # the pack's balance plug in it
    ("F1", 26.96, 42.96, 16.13, 22.86, 7.37),     # the holders
    ("F2", 26.96, 42.96, 31.33, 38.06, 7.37),
    ("F1 fuse", 29.51, 40.41, 17.60, 21.40, 16.3),
    ("F2 fuse", 29.51, 40.41, 32.80, 36.60, 16.3),
    ("K1", 44.50, 70.70, 8.90, 35.10, 26.7),
    ("C1", 73.50, 83.50, 26.00, 36.00, 27.0),     # the 10 x 25 can fitted (Tom, 2026-12-10)
    ("D2", 73.39, 78.61, 5.50, 21.74, 5.7),       # the TVS diodes, DO-201 lying down
    ("D3", 21.50, 37.74, 39.38, 44.62, 5.7),
    ("J3", 25.55, 32.95, 57.15, 62.90, 9.8),
    ("J11", 38.05, 43.95, 59.25, 63.80, 8.0),
    ("J12", 50.05, 67.95, 59.25, 63.80, 8.0),
    ("J4-J8", 84.90, 89.80, 1.55, 55.45, 15.0),
    ("Q1-Q2", 56.75, 62.83, 43.09, 52.83, 7.3),
    ("LED1", 33.77, 37.17, 48.10, 51.90, 8.3),
    ("LED2", 81.77, 85.17, 58.10, 61.90, 8.3),
    ("C2", 71.75, 77.25, 56.25, 58.75, 5.1),
)
PWRB_LOW_H = 3.3                              # the rest: resistors, D1 (DO-41)
PWRB_COMP = [p[5] for p in PWRB_PARTS if p[0] == "K1"][0]   # 26.7, K1 (C1's 27.0 is round: 1.7 under the cap)
PWRB_COMP_AIR = 2.0
PWRB_COMP_X = PWRB_PCB_X0 - PWRB_COMP         # -75.11 K1's top
PWRB_AFT_X = PWRB_COMP_X - PWRB_COMP_AIR      # -77.11 the cover's inner face
PWRB_FUSE_END_Y = min(pwrb_yz(p[1], 0)[0] for p in PWRB_PARTS if p[0].endswith("fuse"))   # 10.53 F1/F2's +y end
# The torso's aft end and the cover's seat: the torso (its skins, deck, skin
# windows and the cover's skin screw holes) was drawn round a flat cover 24.0
# off the board's parts face, and stays so; the cover is a cap (power_cover_v8)
# whose inner face is PWRB_AFT_X, PCAP_PROUD aft of the torso's end.
PCOV_SEAT_X = PWRB_PCB_X0 - 24.0              # -72.41 where the torso's aft-bay features are drawn from
TORSO_AFT_X = PCOV_SEAT_X - COVER_T           # -75.01 the skins' and the deck's aft end
PCOV_SCREW_X = PCOV_SEAT_X + 4.0              # -68.41 the cover's skin screws (torso_v8 COVER_BLOCK)
PCOV_SCREW_Z = (-DECK_T - 0.2 - 3.0, TORSO_BOT_Z + 3.0)                # -8.2 / -68.5
PCAP_X = (PWRB_AFT_X - COVER_T, PWRB_AFT_X)   # -79.71..-77.11 the cap's plate
PCAP_PROUD = TORSO_AFT_X - PCAP_X[0]          # 4.70 aft of the torso
PCAP_CLR = 0.2                                # the cap's inner faces inside the torso's
PCAP_BLOCK_H = 5.8                            # its corner blocks, tall (z): 3.0 to the deck side of the screw
HOUSING_X = (TORSO_AFT_X, HOUSING_FRONT_X)    # -75.01..+53.34 the torso, outer
HOUSING_LEN = HOUSING_X[1] - HOUSING_X[0]                             # 128.35
assert HOUSING_LEN <= D.BED, "torso does not fit the bed"
assert PCAP_X[0] < TORSO_AFT_X, "the cap is the torso's aft end"
# The pack protection board, called the BMS here (BMS_*): BatterySpace's
# PCB-LI3S10A (#3511, silkscreen PCM-L04S20-G72; #371, bench record
# docs/design-v6/2026-12-01-power-lite-pcm-bench.md), wired to the power
# board's W1-W5 (B- and P- through two WAGO 221 lever-nuts, the taps on power
# lite's tap header): W1 B-, W2 P- (14 AWG), W3 B2, W4 B3, W5 B4 (24 AWG); B1,
# T1 and T2 stay open. 60 x 34 mm, 2.5 mm overall (its silkscreen and the
# photo's grid: NOT calipered). It stands 60 tall (z) and 34 across (y) on the
# power cap's inner face (#405, Tom 2026-12-10), beside the relay K1: its bare
# face flat on the cap, its parts face forward, held by its frame
# (bms_frame_v8). Seen from aft, the photo's left edge (C1, C2, P-) is its
# bottom and the photo's bottom edge (B-, J1) its +y edge: P- at its bottom -y
# corner, B- on its +y edge, J1's balance taps high on its +y edge (bms_yz).
# Every lead leaves its parts face (resoldered there), toward power lite.
BMS_L = 60.0                                  # tall (z): measured (Tom, 2026-12-01; silkscreen L60)
BMS_W = 34.0                                  # across (y): measured (Tom, 2026-12-01; silkscreen W34)
BMS_PCB_T = 1.13                              # measured (Tom, 2026-12-10)
BMS_H = 2.5                                   # overall: PCB + its tallest part (Tom: about 2.4; 2.5 designed to)
BMS_PARTS_IN = 0.3                            # its parts come this close to its edges (C1, C2, R27 in the photo)
# ESTIMATE, none listed: FR-4 60 x 34 x 1.5 at 1.85 g/cm3 is 5.7 g; its copper,
# solder and parts (four MOSFETs, two 2512 resistors, the chip) about 2 more
BMS_MASS = 7.5
# its features, scaled from the front photo (figs/2026-12-01-pcm-board-front.jpg;
# origin the component side's bottom-left corner as photographed, px along the
# 60 mm edge, py along the 34; +-0.7 mm): not calipered, printed as drawn
# (Tom, 2026-12-09); correct them from the board if the frame does not fit
BMS_FEAT = {
    "P- hole": (2.7, 31.5),                   # its pad about 6 x 6 in that corner
    "B- hole": (35.5, 3.4),                   # its pad about px 31.5-39.5 on the bottom edge
    "B1": (48.7, 2.5), "B2": (51.7, 2.5), "B3": (55.0, 2.5), "B4": (58.2, 2.5),   # J1 (B1 unused)
    "T1a": (47.3, 32.2), "T1b": (50.0, 32.2), "T2a": (54.2, 32.2), "T2b": (56.9, 32.2),   # unused
}
BMS_PAD_N = 6.0                               # P-'s corner pad, square: TO MEASURE
BMS_BPAD_PX = (31.5, 39.5)                    # B-'s pad along the bottom edge: TO MEASURE
# Where its edges are bare PCB (no part and no pad within 1.5 mm; solder mask
# over traces counts as bare), read from the photo, in photo coordinates. The
# frame's lips grip only these: TO MEASURE (look at the board)
BMS_BARE = {"left": [(0.0, 13.0), (21.0, 27.0)],      # py spans (C1/C2 at 14-21, P- from 28)
            "right": [(5.0, 11.5), (18.0, 29.0)],     # py spans (B4 below 4, R26/R27 at 12-17, T2 above 30)
            "bottom": [(0.0, 12.0), (40.0, 46.5)],    # px spans (bus strip 12-39, B- 31.5-39.5, J1 from 47)
            "top": [(34.5, 46.0)]}                    # px spans: parts 1.7 in (bus strip to 34, T1 from 46.5)
# it stands BMS_LIFT off the cap on pads under its bare edge spans (Tom,
# 2026-12-10), clear of the switch pod's two flush screw heads under it
BMS_LIFT = 1.0
BMS_X = (PWRB_AFT_X + BMS_LIFT, PWRB_AFT_X + BMS_LIFT + BMS_H)     # -76.11 its bare face .. -73.61 its parts
BMS_Y = (4.0, 4.0 + BMS_W)                    # 4.0..38.0: its frame's -y edge 1.5 clear of K1 (y -4.5)
# THE BMS FRAME (bms_frame_v8; Tom, 2026-12-10): one plate BMF_T thick on the
# BMS's parts face round it, lips BMF_LIP over its bare edge spans (BMS_BARE),
# from the cap's bottom edge to under its top spigot; an M2.5 pan head in each
# corner, self-tapping into a boss on the cap's inner face beside the board.
BMF_T = 2.5
BMF_X = (BMS_X[0] + BMS_PCB_T, BMS_X[0] + BMS_PCB_T + BMF_T)          # -74.98..-72.48
BMF_CLAMP = 0.2                               # the bosses stop this short of the frame: its screws clamp the board
BMF_Z = (TORSO_BOT_Z + 0.3, -DECK_T - PCAP_CLR - 1.2 - 0.3)           # -71.2..-6.7 (1.2: the cap's top spigot)
BMS_Z = ((BMF_Z[0] + BMF_Z[1] - BMS_L) / 2, (BMF_Z[0] + BMF_Z[1] + BMS_L) / 2)   # -68.95..-8.95
BMF_LIP = 1.2                                 # over the board's edge
BMF_LIP_END = 0.5                             # a lip stops this short of a bare span's inner end
BMF_BOSS_R = 3.0
BMF_SCREW_OUT = 3.5                           # a screw's axis off the board's long edge
BMF_SCREW_IN = 4.0                            # and in from the frame's end
BMF_SCREW_L = 6.0                             # M2.5 x 6 pan head: 3.5 into the boss and the cap's plate
BMF_Y = (BMS_Y[0] - BMF_SCREW_OUT - BMF_BOSS_R - 0.5, BMS_Y[1] + BMF_SCREW_OUT + BMF_BOSS_R + 0.5)   # -3.0..45.0
BMF_SCREWS_YZ = [(y, z) for y in (BMS_Y[0] - BMF_SCREW_OUT, BMS_Y[1] + BMF_SCREW_OUT)
                 for z in (BMF_Z[0] + BMF_SCREW_IN, BMF_Z[1] - BMF_SCREW_IN)]
assert BMS_Z[0] - BMF_Z[0] >= 2.0, "the frame's end bars are too thin"


def bms_yz(px, py):
    """A point on the board in the photo's coordinates (BMS_FEAT) -> pelvis-local (y, z)."""
    return BMS_Y[1] - py, BMS_Z[0] + px


# the cap's +y corner blocks (torso_v8 COVER_CLR, COVER_BLOCK): their inboard face
PCAP_BLOCK_W = 6.0
PCAP_BLOCK_IN_Y = TORSO_IN_HW - PCAP_CLR - PCAP_BLOCK_W                 # 51.26
assert BMF_Y[1] <= PCAP_BLOCK_IN_Y - 1.0, "the frame runs into the cap's +y corner blocks"
for _k, (_px, _py) in BMS_FEAT.items():
    assert 0.0 < _px < BMS_L and 0.0 < _py < BMS_W, _k
# battery: OVONIC 3S 4200 mAh 130C XT60 (#107, ordered 2026-10-07), WEIGHED
# 205 g (Tom, 2026-10-14); its size is still the listing's 96 x 44.5 x 25.5 mm
# -- measure it. Transverse, centred on the cells, on the pelvis's ceiling (the
# battery floor), between the torso's inner walls.
BATT = (96.0, 44.5, 25.5)                     # length (y), width (x), height (z)
BATT_MASS = 205.0
_bcx = (D.YAW_CASE_X_REAR + D.YAW_CASE_X_FRONT) / 2                    # -12.5, the cells' centre
BATT_X = (_bcx - BATT[1] / 2, _bcx + BATT[1] / 2)                     # -34.75..+9.75
# The pack lies on two 1.5 mm adhesive foam pads on the pelvis's ceiling (BOM):
# the yaw servos' free-hub posts come up flush with its top face and turn
# with the hip, and each yaw servo's lead comes up through the ceiling under
# the pack and runs flat between the pads to the gap behind it. Ribs on the
# torso's walls locate it fore and aft; the neck floor (with a foam pad) holds
# it down. No belt: there is nowhere under the ceiling for one to pass but
# the servos.
BATT_PAD_T = 1.5
BATT_Z = (CELL_TOP_Z + BATT_PAD_T, CELL_TOP_Z + BATT_PAD_T + BATT[2])  # -34.5..-9.0
BATT_HY = BATT[0] / 2                         # 48.0 half length
BATT_RIB_CLR = 0.5                            # rib face .. pack, each end
assert BATT_Z[1] <= -DECK_T - 1.0, "pack does not fit under the deck"
assert BATT_HY + 1.0 <= TORSO_IN_HW, "pack is longer than the torso is wide"
assert AFT_WALL_X[1] <= BATT_X[0] - BATT_RIB_CLR and BATT_X[1] + BATT_RIB_CLR <= FWD_WALL_X[0], \
    "pack does not fit between the torso's walls"
# battery DOOR (Tom, 2026-10-14: the pack swaps with at most one screw): one
# door in the +y skin over the battery layer and the power board's J1, so the
# pack's XT60 unplugs from J1 and the pack slides out sideways (+y). The tab
# is its aft edge, a bevelled tongue that tucks behind the power bay's skin;
# the screw is one M2.5 x 8 flat head through its front edge into a post on
# the front inner wall's aft face, beside the pack.
DOOR_Z = (CELL_TOP_Z - 2.0, -DECK_T - 3.0)    # -38.0..-8.0 opening: under the deck rail; J1's plug clears the sill
DOOR_X = (-59.0, FWD_WALL_X[1] + 1.19)        # -59.0..+17.0 opening in the skin
DOOR_CLR = 0.2                                # door .. opening, and its inner face .. the skin's inner plane
DOOR_IN_Y = TORSO_IN_HW + DOOR_CLR            # 57.66 door's inner face
DOOR_TONGUE_T = 1.6                           # tongue's reach inboard of the skin's inner face
DOOR_BEVEL = 0.84                             # aft edge: dx per dy (40 deg off the plate's normal)
DOOR_POST_X = (BATT_X[1] + BATT_RIB_CLR + 0.1, FWD_WALL_X[1])       # +10.35..+15.81
DOOR_POST_Y0 = 51.0
DOOR_POST_BOT_Z = -28.0
DOOR_SCREW = ((DOOR_POST_X[0] + DOOR_POST_X[1]) / 2, (DOOR_Z[0] + DOOR_Z[1]) / 2)   # (x, z): (13.08, -23.0)
DOOR_SCREW_L = 8.0
DOOR_STOP_Y = BATT_HY + 0.5                   # the pack's end stops (door ribs, -y block): 0.5 off the pack
assert DOOR_Z[0] < BATT_Z[0] and BATT_Z[1] < DOOR_Z[1], "the pack does not pass through the door"
assert DOOR_X[0] < BATT_X[0] and BATT_X[1] < DOOR_POST_X[0] < DOOR_X[1], "the pack does not pass the door's post"
assert DOOR_SCREW[1] - 2.5 >= DOOR_POST_BOT_Z + 2.0, "the door screw runs out of its post"
# The pack's balance plug at a pack swap (Tom, 2026-11-04): J2 is under the
# BMS and below the door's sill, so a 3S JST-XH balance extension lead stays
# plugged into J2 and parks its free end -- a male (pin) XH housing, mating
# face up -- in the BALANCE PARK (balance_park_v8): a cup foam-taped to the aft
# inner wall's aft face in the room beside the board's +y edge, under J1's
# plug, the male's top at the door's sill. The pack's balance plug goes onto
# it, and comes off it, through the door's opening. The male end is taken as
# JST's B4B-XH-A body (12.4 x 5.75 x 7.0, JST XH drawing): MEASURE THE LEAD'S
# END ON ARRIVAL; the pack's XHP-4 stands 2.8 over it mated (the XH mated
# height 9.8 over a 7.0 header) and its wires turn within 5 more.
BAL_MALE = (12.4, 5.75, 7.0)                  # across (y), deep (x), tall (z: pins up)
BAL_CLR = 0.15                                # the male in the cup, per side
BAL_WALL = 1.6
BAL_TAPE = 1.0
BAL_PLUG_ABOVE = 9.8 - 7.0 + 5.0              # the pack's plug and its wires' turn over the male's top
BAL_Y = 48.5                                  # the cup's centre across
BAL_TOP_Z = DOOR_Z[0]                         # -38.0 the male's top: the door's sill
BAL_X0 = PWRB_WALL_X[0] - BAL_TAPE            # -41.81 the cup's face on the tape
BAL_IN_X = (BAL_X0 - BAL_WALL, BAL_X0 - BAL_WALL - BAL_MALE[1] - 2 * BAL_CLR)   # -43.41..-49.46 the pocket
BAL_IN_Y = (BAL_Y - BAL_MALE[0] / 2 - BAL_CLR, BAL_Y + BAL_MALE[0] / 2 + BAL_CLR)  # 42.15..54.85
BAL_FLOOR_Z = BAL_TOP_Z - BAL_MALE[2]         # -45.0 the male sits on the floor
BAL_RIM_Z = BAL_TOP_Z - 2.0                   # -40.0 the cup's rim: 2 mm of the male to grip
assert BAL_IN_Y[1] + BAL_WALL <= TORSO_IN_HW - 1.0, "the balance park is too close to the +y skin"
assert BAL_IN_Y[0] - BAL_WALL >= PWRB_Y[1] + 0.4, "the balance park is too close to the board's +y edge"
assert BAL_TOP_Z + BAL_PLUG_ABOVE <= pwrb_yz(0, PWRB_PARTS[0][4])[1] - 1.0, \
    "the pack's balance plug on the park runs into J1's plug"
# --- THE CAP'S SWITCHES (Tom, 2026-11-04): the MAIN SWITCH and the E-STOP,
# side by side in the SWITCH POD (switch_pod_v8), one block screwed onto the
# cap's outer face at its top, both levers UP and throwing across the robot
# (y). The MAIN SWITCH is a heavy toggle, "20A 125VAC", SPST, two screw
# terminals on the back, on W6/W7 (14 AWG, up to 15 A). Its body (27 mm
# behind the panel) does not fit between the cap and the board (28.7 mm,
# less the parts and the wires), so both bodies hang in the pod, outside the
# bay. Measured by Tom with calipers, 2026-11-04, except where marked.
SW_BUSH_D = 11.8                              # the bushing's thread
SW_HOLE_D = SW_BUSH_D + 0.4                   # 12.2, the panel hole (the repo's +0.4 clearance)
SW_THREAD_L = 9.25                            # its usable thread
SW_BODY = (30.0, 15.5, 19.0)                  # along the throw, across it, deep behind the panel
SW_TERM_L = 8.0                               # the screw terminals behind the body: 27 in all
SW_LEVER_L = 17.0                             # ESTIMATE (Tom's photo): the lever past the bushing's end
SW_LEVER_D = 6.0                              # ESTIMATE: its girth
SW_THROW_DEG = 15.0                           # ESTIMATE: each way from upright
SW_NUT_T = 2.4                                # ASSUMED, to measure: the panel nut
SW_NUT_AF = 14.3                              # ASSUMED, to measure: across its flats
SW_WASHER_T = 0.0                             # none (Tom)
SW_ENGAGE = 1.0                               # thread left past the nut, so it engages fully
SW_PANEL_T = 3.0                              # the pod's panels the bushings go through
assert SW_PANEL_T + SW_WASHER_T + SW_NUT_T + SW_ENGAGE <= SW_THREAD_L, \
    "the bushing's thread does not reach through the panel and the nut"
# Its bushing is keyed (Tom, 2026-11-04: a keyway along its threads), so a
# tab in the panel's hole stops it turning. The slot's width and depth are
# TO MEASURE (asked); until then the tab is narrow and shallow, for a slot
# about 1.5 wide, and runs only the top 2 mm of the 3 mm panel, in case the
# slot stops short of the body. It sits on the throw's axis, at -y.
SW_KEY_W = 1.0                                # TO MEASURE: the tab's width (0.25 a side in a 1.5 slot)
SW_KEY_IN = 0.5                               # TO MEASURE: its reach into the slot, past the thread's crest
SW_KEY_L = 2.0                                # TO MEASURE: its length, down from the panel's top
SW_KEY_ANG = -90.0                            # TO MEASURE: its side of the hole, deg about z from +x (-y)
SW_KEYWAY = (1.5, 0.8)                        # ASSUMED, to measure: the bushing's slot, wide and deep (the mock's)
assert SW_KEY_L <= SW_PANEL_T
# clearance buffers (Tom, 2026-11-04: "make sure to add some buffer for
# clearances for the wires or whatever"): the room the CAD keeps round them
TERM_MARGIN = 3.0                             # round a terminal and its lug, every side
LUG_14 = 7.0                                  # a 14 AWG ring lug and its wire's turn, past the terminal screws
LUG_24 = 4.0                                  # a 24-26 AWG wire soldered to a lug and its turn, past the lug
WIRE_MARGIN = 2.0                             # round a free run of wire
WIRE_OD_14 = 3.4                              # silicone 14 AWG
WIRE_OD_24 = 1.4
SW_ENV = SW_BODY[2] + SW_TERM_L + LUG_14 + TERM_MARGIN             # 37: body, terminals, lugs, margin
# The E-STOP (Tom, 2026-11-04): an E-Switch 100SP1T1B1M1QEH miniature toggle
# -- SPDT ON-NONE-ON (SP1), the standard lever (T1), a threaded 1/4-40 bushing
# (B1), solder lugs (M1), silver contacts, epoxy seal, with its hardware (H)
# -- on J11 (a PHR-2 lead, 24-26 AWG on the lugs), across its terminals 2
# (common) and 3, which close with the lever thrown toward terminal 1 (the
# datasheet's POS. 1). Terminal 1 is inboard (+y): lever IN (toward the
# main switch) is RUN and OUT (-y, toward the pod's end wall) is STOP. Its
# keyway, on terminal 3's side, is then outboard. From the datasheet (E-Switch 100 series, 11.4.2025: function
# p.2, lever p.5, bushing p.6-7, lugs p.8); its hardware is not drawn there
# (ASSUMED, measure it).
ES_BODY = (12.70, 6.86, 8.89)                 # along the throw (y), across it (x), deep behind the panel
ES_LUG_L = 3.96                               # the solder lugs past the body
ES_LUG_PITCH = 4.70                           # terminals 1-2-3, along the throw
ES_LUG_W = 2.03                               # each lug: wide (across the throw), thick (p.8)
ES_LUG_T = 0.76
ES_BUSH_D = 6.35                              # 1/4-40 UNS
ES_HOLE_D = ES_BUSH_D + 0.4                   # the datasheet's 6.35 panel hole, +0.4 for a printed hole
ES_BUSH_L = 8.89                              # B1: the threaded bushing's length (p.6; its thread's is not dimensioned)
ES_KEY_W = 0.85                               # the panel's anti-rotation tab (p.7), in the bushing's 1.02 keyway
ES_KEY_R = ES_BUSH_D / 2 - 0.55               # 2.63 its face from the axis: 0.55 into the 6.35 hole
ES_KEYWAY = (1.02, 0.67)                      # the bushing's keyway, wide and deep (p.6)
ES_KEY_ANG = -90.0                            # the tab's side of the hole, deg about z from +x: outboard (-y)
ES_LEVER_L = 10.41                            # T1: past the bushing's end
ES_LEVER_D = 2.9
ES_THROW_DEG = 25.0                           # each way
ES_NUT_AF = 7.94                              # ASSUMED (5/16 in), to measure: its hex nut
ES_NUT_T = 2.4                                # ASSUMED, to measure
ES_WASHER_T = 0.5                             # ASSUMED, to measure: its lockwasher
assert SW_PANEL_T + ES_WASHER_T + ES_NUT_T + SW_ENGAGE <= ES_BUSH_L, \
    "the E-stop's bushing does not reach through the panel and its nut"
ES_ENV = ES_BODY[2] + ES_LUG_L + LUG_24 + TERM_MARGIN               # 19.85 behind its panel
# its lever's reach, pivoting at the body's face (a bound): its tip 19.3 out
# along the axis, 9.6 off it either way with its girth
ES_TIP = ES_BUSH_L + ES_LEVER_L               # 19.30 from the body's face
ES_REACH = ES_TIP * math.sin(math.radians(ES_THROW_DEG)) + ES_LEVER_D / 2   # 9.61
# THE POD: one block on the cap's outer face at its top, 26 mm proud, its
# top flush with the deck's (Tom, 2026-11-04), the switches' bodies hanging
# in it. Its top is one POCKET round both levers, walled on every side (the
# cap's face is its front), each lever's tip 2 mm or more under the rim. The
# main switch's panel is its floor at +y; the E-stop stands on a PLATFORM at
# the -y end, higher, so its tip is 2 mm under the rim too. The E-stop sits
# with its STOP side close to the pod's end wall (its lever's keep-out
# touching it) and its RUN side open to the pocket, ES_FINGER clear of the
# main switch's lever: a finger reaches in and pushes it OUT to stop; in
# STOP its tip is 3 mm off the end wall, so nothing can get behind it to
# push it back IN, and anything that reaches it from the pocket can only
# push it OUT. Four M2.5 x 8 flat heads from the cap's inner face into the
# side walls' front edges: no ears.
SWP_IN_X = SW_BODY[1] + 2 * TERM_MARGIN + 2.0                     # 23.5 deep inside: the body, margins, a nut socket
SWP_WALL = 2.5                                # its aft wall and floor
SWP_X = (PCAP_X[0] - SWP_IN_X - SWP_WALL, PCAP_X[0])              # -105.71..-79.71
SW_AXIS_X = PCAP_X[0] - SWP_IN_X / 2                              # -91.46 both bushings' axes
SWP_SIDE = 6.0                                # the side walls: the screws go into their front edges
SWP_RIM_Z = 0.0                               # the pod's top: the deck's top
SW_ROOM_HY = SW_BODY[0] / 2 + TERM_MARGIN + 0.5                   # 18.5 half the main switch's room
ES_REACH_KO = ES_REACH + TERM_MARGIN          # 12.61 the E-stop's lever keep-out, each way along its throw
SW_REACH_KO = SW_LEVER_L * math.sin(math.radians(SW_THROW_DEG)) + SW_LEVER_D / 2   # 7.40 the main's, across
ES_FINGER = 14.0                              # a fingertip, between the E-stop's tip at RUN and the main's lever
ES_STEP = 2.0                                 # the wall at the E-stop platform's inboard edge
ES_ROOM_IN = ES_BODY[0] / 2 + TERM_MARGIN + 0.5                   # 9.85 its body's room inboard of its axis
SW_ES_DY = max(ES_REACH + ES_FINGER + SW_REACH_KO,                # 31.01 the axes apart
               ES_ROOM_IN + ES_STEP + SW_ROOM_HY)
SWP_HW = (2 * SWP_SIDE + ES_REACH_KO + SW_ES_DY + SW_ROOM_HY) / 2  # 37.06 half the pod's width
ES_Y = -SWP_HW + SWP_SIDE + ES_REACH_KO                           # -18.45 the E-stop's axis
SW_Y = ES_Y + SW_ES_DY                                            # 12.56 the main switch's axis
ES_STEP_Y = (ES_Y + ES_ROOM_IN, ES_Y + ES_ROOM_IN + ES_STEP)      # the platform's inboard wall
SW_LEVER_TOP_Z = SWP_RIM_Z - 2.0                                  # -2.0 the main lever's tip
SWP_TOP_Z = SW_LEVER_TOP_Z + SW_PANEL_T - SW_THREAD_L - SW_LEVER_L  # -25.25 the main switch's panel's top
ES_TIP_Z = SWP_RIM_Z - 2.0                                        # -2.0 the E-stop's lever's tip, upright
ES_SHELF_Z = ES_TIP_Z + SW_PANEL_T - ES_TIP                       # -18.30 its platform's top
SWP_WELL_Z = SWP_RIM_Z
SW_TERM_END_Z = SWP_TOP_Z - SW_PANEL_T - SW_BODY[2] - SW_TERM_L   # -55.25
ES_TERM_Y = {k: ES_Y + (2 - k) * ES_LUG_PITCH for k in (1, 2, 3)}  # terminal 1 inboard
# the cap's passage for both switches' wires, a notch in its bottom edge into
# the bay over the board's bottom parts (J11, J12): (y0, y1), (z0, z1); the
# pod's channel runs at its middle, under the main switch's terminals' room
SWP_CH_Z = SWP_TOP_Z - SW_PANEL_T - SW_ENV - 1.25                 # -66.5
SW_PASS = ((-26.0, -5.0), (SWP_CH_Z - 6.0, SWP_CH_Z + 6.0))
SWP_FLOOR_Z = SWP_CH_Z - WIRE_OD_14 - WIRE_MARGIN - 0.1           # -72.0 the floor's top
SWP_BOT_Z = SWP_FLOOR_Z - SWP_WALL                                # -74.5 3.0 under the torso's bottom
assert SWP_TOP_Z - SW_PANEL_T - SW_ENV >= SWP_CH_Z, "the channel is in the main switch's terminals' room"
assert ES_SHELF_Z - SW_PANEL_T - ES_ENV > SWP_FLOOR_Z + 2 * WIRE_MARGIN + WIRE_OD_24
assert ES_SHELF_Z > SWP_TOP_Z, "the E-stop's platform is under the main switch's panel"
assert -SWP_HW + SWP_SIDE < SW_PASS[0][0] and SW_PASS[0][1] < SWP_HW - SWP_SIDE, "the passage is not inside the pod"
assert ES_BODY[1] / 2 + TERM_MARGIN <= SWP_IN_X / 2 and SW_BODY[1] / 2 + TERM_MARGIN <= SWP_IN_X / 2
assert ES_Y - ES_BODY[0] / 2 - TERM_MARGIN >= -SWP_HW + SWP_SIDE + 0.5, "the E-stop's body is in the end wall"
assert SWP_HW + 6.0 <= HOUSING_BOT_HW, "the switch pod is wider than the torso"
# --- THE ACTIVATION BUTTON (#371; Tom, 2026-12-01): the protection board
# comes up off at every power-up and after every cut-off; a press of this
# button links its B- and P- through 470 ohm and turns it on (press it with
# the main switch off, then switch on). A RadioShack 275-1549 "SPDT Momentary
# Mini Switch": a panel-mount push-button, threaded bushing, black cap, three
# solder lugs (NC, COM, NO); COM and NO used, the 470 ohm soldered inline at
# the NO lug. No drawing exists: every size below is estimated from Tom's
# photos (bench record, "The activation button"; +-0.5 mm), printed as drawn
# without a caliper pass (Tom, 2026-12-09); correct it from the button if the
# pod does not fit.
# It reaches about 21 mm behind its panel, so it cannot sit over the board
# (7.7 mm to the cap) nor beside it (about 10 mm to the +y skin): it hangs in
# the SWITCH POD, through the pod's -y side wall, axis across the robot (y),
# its body below the E-stop's, pressed from outside along +y. The wall is
# thinned to a 3 mm panel by a round recess in its outer face, and a GUARD
# POCKET on that side of the pod (its aft wall, a fin above and below, the
# cap's plate in front, open outboard) keeps the cap BTN_CAP_UNDER under its
# rim, as the pocket on top does for the levers.
BTN_BUSH_D = 6.0                              # TO MEASURE: reads as M6 x 0.75, not 1/4 in
BTN_HOLE_D = 6.5                              # the panel hole: takes M6 or 1/4 in
BTN_BUSH_L = 10.0                             # TO MEASURE: the bushing past the body's face
BTN_PLUNGER_D = 2.7                           # TO MEASURE
BTN_PLUNGER_L = 8.8                           # TO MEASURE: past the bushing's end, released
BTN_CAP_D = 8.7                               # TO MEASURE
BTN_CAP_L = 8.0                               # TO MEASURE (the bag photo)
BTN_CAP_TOP = 1.0                             # ASSUMED, TO MEASURE: the cap's top past the plunger's tip
BTN_NUT_AF = 7.75                             # TO MEASURE (7.5-8)
BTN_NUT_T = 2.0                               # TO MEASURE
BTN_LOCK_D = 10.3                             # TO MEASURE: the internal-tooth lock washer
BTN_LOCK_T = 0.6                              # ASSUMED, TO MEASURE
BTN_KEY_D = 12.0                              # TO MEASURE: the keyed washer
BTN_KEY_T = 0.8                               # ASSUMED, TO MEASURE
BTN_KEY_TAB_R = 6.0                           # TO MEASURE: its bent tab's distance from the axis
BTN_KEY_TAB_D = 1.6                           # the panel's hole for that tab (its width ASSUMED 1.0)
BTN_BODY = (14.0, 10.0, 13.0)                 # along the lugs' row (z), across (x), deep (y): TO MEASURE;
                                              # the 10.0 is in neither photo (ASSUMED)
BTN_BARRIER = 3.5                             # TO MEASURE: the barriers between the lugs
BTN_LUG_L = 4.0                               # TO MEASURE (3.5-4 past the barriers)
BTN_LUG_PITCH = 4.8                           # TO MEASURE
BTN_BEHIND = 25.0                             # the room kept behind the panel: about 21 with its lugs, 25 with the leads
BTN_SIDE_CLR = 1.0                            # round the body's outline in that room
BTN_PANEL_T = SW_PANEL_T                      # 3.0: the wall's inner 3 mm, the body's face on its inner face
BTN_RECESS_D = BTN_KEY_D + 1.0                # 13.0, the recess in the wall's outer face, down to the panel
# the stack on the outside: keyed washer, lock washer, nut, and thread past it
assert BTN_PANEL_T + BTN_KEY_T + BTN_LOCK_T + BTN_NUT_T + SW_ENGAGE <= BTN_BUSH_L, \
    "the button's bushing does not reach through the panel and its nut"
assert BTN_PANEL_T + BTN_KEY_T + BTN_LOCK_T + BTN_NUT_T <= SWP_SIDE + 0.5 + BTN_BUSH_L
assert BTN_BODY[2] + BTN_BARRIER + BTN_LUG_L + 2.0 <= BTN_BEHIND, "no room for the leads on its lugs"
BTN_PANEL_Y = (-SWP_HW + SWP_SIDE - BTN_PANEL_T, -SWP_HW + SWP_SIDE)  # -34.06..-31.06 the panel
BTN_ROOM_Y = (BTN_PANEL_Y[1], BTN_PANEL_Y[1] + BTN_BEHIND)            # -31.06..-6.06 the room behind it
BTN_BUSH_END_Y = BTN_PANEL_Y[1] - BTN_BUSH_L                          # -41.06
BTN_CAP_TOP_Y = BTN_BUSH_END_Y - BTN_PLUNGER_L - BTN_CAP_TOP          # -50.86 the cap's top, released
BTN_CAP_UNDER = 1.5                           # the cap's top under the guard pocket's rim
BTN_GUARD_Y = BTN_CAP_TOP_Y - BTN_CAP_UNDER                           # -52.36 the rim
BTN_GUARD_HZ = 9.5                            # the pocket's half height: a fingertip on an 8.7 cap
BTN_GUARD_WALL = SWP_WALL                     # 2.5 its fins and aft wall
# where: its room keeps clear of everything else in the pod -- above, the
# E-stop's body (ES_ENV) and its lead's turn aft (ES_LEAD_X, 3.4 round the
# wires); below, the main switch's 14 AWG pair along the floor's channel
# (5.4 round the pair); +y, the main switch's terminals' room (TERM_MARGIN
# round its body); aft, the E-stop's lead going down; forward, the cap
BTN_X = -88.0                                                         # its axis: the recess 1.8 inside the pod's front face
BTN_Z = -52.8                                                         # its axis
BTN_ROOM_HX = BTN_BODY[1] / 2 + BTN_SIDE_CLR                          # 6.0
BTN_ROOM_HZ = BTN_BODY[0] / 2 + BTN_SIDE_CLR                          # 8.0
ES_LEAD_X = SWP_X[0] + SWP_WALL + (WIRE_OD_24 + WIRE_MARGIN)          # -99.81 the E-stop's pair down the pod, aft of the button
assert BTN_ROOM_Y[1] <= SW_Y - SW_BODY[0] / 2 - TERM_MARGIN, "the button's room runs into the main switch's terminals' room"
assert BTN_Z + BTN_ROOM_HZ <= ES_SHELF_Z - SW_PANEL_T - ES_ENV - (WIRE_OD_24 + WIRE_MARGIN), \
    "the button's room runs into the E-stop's body and its lead's turn"
assert BTN_Z - BTN_ROOM_HZ >= SWP_CH_Z + WIRE_OD_14 + WIRE_MARGIN, "the button's room runs into the main pair's channel"
assert BTN_X - BTN_ROOM_HX >= ES_LEAD_X + WIRE_OD_24 + WIRE_MARGIN, "the button's room runs into the E-stop's lead"
assert BTN_X + BTN_ROOM_HX <= SWP_X[1], "the button's room runs into the cap"
assert BTN_X + BTN_RECESS_D / 2 <= SWP_X[1] - 1.5, "the recess breaks the pod's front face"
assert BTN_X - BTN_CAP_D / 2 >= SWP_X[0] + BTN_GUARD_WALL + 8.0, "no room aft of the cap for a fingertip"
assert -BTN_GUARD_Y + 3.0 <= HOUSING_BOT_HW, "the button's guard reaches past the torso's side"
assert BTN_GUARD_HZ >= BTN_RECESS_D / 2 + 2.0 and BTN_GUARD_HZ >= BTN_CAP_D / 2 + 4.0
# power board envelope (the rollup's box, sim/build_v6_inertia.py)
PWR_BOARD = (PWRB_OUTLINE[0], PWRB_T + PWRB_COMP, PWRB_OUTLINE[1])  # y, x, z
PWR_X = (PWRB_COMP_X, PWRB_PCB_X1)
PWR_Y = PWRB_Y
PWR_Z = (PWRB_BOT_Z, PWRB_TOP_Z)
# the pack protection board's (the rollup's box)
BMS_BOX = (BMS_W, BMS_H, BMS_L)               # y, x, z
BMS_C = ((BMS_X[0] + BMS_X[1]) / 2, (BMS_Y[0] + BMS_Y[1]) / 2, (BMS_Z[0] + BMS_Z[1]) / 2)
# hip-yaw bearing HOUSING (yaw_bearing_housing.py): the bearings' outer-race
# seats (skirt, recess, shoulder) for both hips in one print, screwed UP to
# the underside of the cell block after the yaw servos, with the bearings in
# it; the carriers then go up through the bearings. It is not part of the
# pelvis print because the yaw servo goes up into its cell through the space
# the shoulder ring occupies (its cable end reaches SV_AXIS_FROM_REAR = 35.11
# from the yaw axis; the ring is r 31.3..35.5).
YAW_HOUSING_Z = (YAW_BRG_RECESS_Z[0] - 0.5, YAW_BOX_BOT_Z)   # -81.3..-72.0, pelvis-local
YAW_HOUSING_EAR_T = 4.0                  # the screw bars, from the top face down
YAW_HOUSING_SCREW_L = 8.0                # M2.5 x 8 flat head: 4.0 through the bar, 4.0 into the pelvis
YAW_HOUSING_PILOT_DEPTH = 5.0            # pelvis pilot, above YAW_BOX_BOT_Z
YAW_HOUSING_BOSS_H = 7.0                 # pelvis pilot boss, above YAW_BOX_BOT_Z (then a 45 deg cone)
YAW_HOUSING_BOSS_R = 3.0
# screw positions, pelvis-local (x, y), all in the PELVIS (the torso is not
# in the leg's load path): far enough from both hip axes that a 7 mm driver
# (D.ACCESS_D) clears each skirt, and off the servo cells.
# - front, on the centre line: a boss on the front web's inner face, in the
#   centre channel, flush with the pelvis's front face (the torso's wall is
#   0.2 in front of it);
# - rear-inboard: the same on the rear web, beside the inner cheeks;
# - rear-outboard: a lug standing 5 mm aft of the rear web, behind the cell's
#   cable end, inboard of the power board's lower standoffs; the torso's aft
#   wall is notched round it.
# A housing printed to the earlier positions was re-drilled to these from a 1:1
# template (2026-10-15), and its rear bar trimmed to yaw_bearing_housing
# REAR_BAR's 49.5: moving any of them (or the front screw) strands that part.
YAW_HOUSING_SCREWS_L = (
    (-40.0, 46.0),    # rear-outboard lug (L; R mirrors in y)
    (-35.0, 22.0),    # rear-inboard
)
YAW_HOUSING_SCREW_FRONT = (10.0, 0.0)
YAW_HOUSING_SCREWS = tuple((x, s * y) for s in (1, -1) for x, y in YAW_HOUSING_SCREWS_L) + (YAW_HOUSING_SCREW_FRONT,)
for _hx, _hy in YAW_HOUSING_SCREWS:
    for _by in (HIP_SEP / 2, -HIP_SEP / 2):
        assert math.hypot(_hx, _hy - _by) >= YAW_BRG_SKIRT_OD / 2 + D.ACCESS_D / 2 + 0.5, \
            "a housing screw is too close to a skirt for the driver"
assert YAW_HOUSING_SCREW_FRONT[0] + YAW_HOUSING_BOSS_R <= PELVIS_X[1] + 1e-9, \
    "the front housing boss must stay inside the pelvis's front face"
assert YAW_HOUSING_SCREWS_L[1][0] - YAW_HOUSING_BOSS_R >= PELVIS_X[0] - 1e-9, \
    "the rear-inboard housing boss must stay inside the pelvis's rear face"
assert YAW_HOUSING_SCREWS_L[1][1] + YAW_HOUSING_BOSS_R <= HOUSING_CHAN_HW, \
    "the rear-inboard housing boss must stay in the centre channel"
assert YAW_HOUSING_SCREWS_L[0][0] + YAW_HOUSING_BOSS_R <= D.YAW_CASE_X_REAR - D.YAW_SEAT_GAP \
    and YAW_HOUSING_SCREWS_L[0][1] + YAW_HOUSING_BOSS_R <= PELVIS_HW, \
    "the rear-outboard lug must stay off the cell and inside the pelvis's width"
assert min(abs(y) for y, _ in PWRB_HOLES_YZ if y < 0) - PWRB_BOSS_R >= YAW_HOUSING_SCREWS_L[0][1] + YAW_HOUSING_BOSS_R + 0.3 + 0.5, \
    "the power board's -y lower standoff must clear the rear-outboard lug's notch"
assert PWRB_PCB_X1 + PWRB_UNDER <= YAW_HOUSING_SCREWS_L[0][0] - YAW_HOUSING_BOSS_R - 0.3 - 0.5, \
    "the power board's leads must clear the rear-outboard lug"
# deck
DECK_X = HOUSING_X                            # the deck is the torso's lid, full footprint
DECK_HW = HOUSING_HW
# neck: STS3215 standing ON the deck, output axis vertical, horn UP; the case
# is retained the way the yaw cells hold theirs, inverted: a shallow well in
# the deck top locates the case (YAW_SEAT_GAP fit) and 4x M2.5 through the
# well floor into the case's IDLER-side face holes (rows 8.30 / 32.75 behind
# the axis, +-10.25). The axis sits NECK_X aft of centre so the case (10.11
# fwd / 35.11 aft of the axis) is centred on the deck.
NECK_X = 0.0
NECK_AXIS_ABOVE_DECK = D.SV_IDLER_CASE_FACE * -1.0 + 0.0             # case idler face ON the deck -> axis 14.75 up... see below
# the case stands on its idler-side face: that face is at -14.75 from the axis
# along the axis, so the axis is 14.75 above the deck top, the horn face at
# +20.45 -> 35.20 above the deck, the horn disc top ~ +21.3.
NECK_AXIS_Z = D.SV_TOPFACE - D.SV_TOPFACE + 14.75                    # 14.75 above the deck top
NECK_HORN_FACE_Z = NECK_AXIS_Z + D.SV_HORN_FACE                      # 35.20 above the deck top
NECK_WELL_D = 3.0                             # seat depth below the deck top (the floor's top face)
NECK_WELL_HW = (D.SV_WID / 2 + D.YAW_SEAT_GAP, )                     # +-12.66 across
NECK_WELL_X = (-D.SV_AXIS_FROM_REAR - D.YAW_SEAT_GAP, D.SV_AXIS_FROM_OUT_END + D.YAW_SEAT_GAP)   # -35.41..+10.41
# The deck's battery aperture (torso_v8 cuts it; the pack lifts
# out through it). The neck servo's footprint lies ENTIRELY inside it, so the
# deck cannot seat the neck: the seat is a separate FLOOR PLATE (neck_floor.py)
# screwed to the neck tube's walls, which drops into this aperture.
# aft edge as it was (the neck floor's aft pads need it); forward edge just
# clear of the pack, short of the girdle's clavicle web (x >= 10.61)
DECK_APER_X = (PELVIS_X[0] + 1.5, BATT_X[1] + 0.75)                   # -36.51..+10.50
DECK_APER_HY = HIP_SEP / 2 + D.YAW_BOX_HW_OUT - D.WALL                                  # 54.66
# --- neck floor (issue #90) --------------------------------------------------
# A 2 mm plate under the neck servo at the old well depth, so the neck's height
# is unchanged: floor top at -NECK_WELL_D, floor bottom at the deck-bottom plane.
# Four PADS stand up from it to the case's idler face (z = 0) at the four stator
# screw rows (the yaw cells' pattern: M2.5 x 8 flat-heads UP into the idler-face
# rows 8.30 / 32.75, +-10.25), trimmed clear of the rotating idler disc and hub
# and of the moulded back-cover platform, which all stand proud of that face.
# The plate is its own print (it hangs below the girdle's print plane) and is
# held by four M2.5 x 8 flat-heads UP into bosses on the neck tube's side walls.
NECK_FLOOR_Z = (-DECK_T, -NECK_WELL_D)                                # (-5.0, -3.0)
NECK_FLOOR_X = (DECK_APER_X[0] + 0.3, DECK_APER_X[1] - 0.3)           # 0.3 in from the aperture edges
NECK_FLOOR_HY = NECK_WELL_HW[0] + D.WALL                              # 15.26 == the tube's outer face
NECK_PAD_R = 3.5                                                      # the yaw-cell stator pad radius
NECK_PAD_XY = [(-row, s * D.CASE_HOLE_LAT) for row in D.YAW_CASE_HOLES_IDLER for s in (1, -1)]
NECK_DISC_RELIEF_R = 19.2 / 2 + 0.6                                   # idler disc O19.2 turns: 0.6 air
NECK_HUB_RELIEF = (4.5, 0.6)                                          # (r, depth) pocket under the idler hub
NECK_STATOR_CB = 1.0                                                  # counterbore under each stator head:
                                                                      # the head seats 1 mm up, M2.5 x 8 bites 4.0
NECK_LUG_X = (-26.0, 4.0)                                             # between the aft tie (x <= -31) and the
                                                                      # clavicle (x >= 10.61): open air above
NECK_LUG_Y = NECK_FLOOR_HY + 2.5                                      # 17.76: bosses overlap the tube wall 1 mm
NECK_LUG_R = 4.5                                                      # 1.5 mm of wall round the 6 mm counterbore
NECK_LUG_CB = 3.0                                                     # counterbore: the head seats at z -2.0
NECK_BOSS_R = 3.5                                                     # boss on the tube wall; pilot wall 2.5
NECK_BOSS_H = 9.0                                                     # boss on the tube wall, z 0..9 (prints base-down)
NECK_BOSS_PILOT = 7.0                                                 # 2.05 pilot depth; M2.5 x 8 bites 6.0
NECK_LEAD_WIN = (-D.SV_CONN_L[1] - 1.0, -D.SV_CONN_L[0] + 1.0)        # x band under the connector trench
# edge rails on the floor's top, under the tube walls, full length: they tie the
# plate's fore and aft halves across the lead window (on +y as a bridge over the
# leads' exit), so the plate is a closed ring, not a U (Tom, 2026-10-24)
NECK_RAIL_HY0 = NECK_WELL_HW[0]                                       # 12.66: the tube's inner face, 0.3 off the case
NECK_RAIL_TOP = -0.3                                                  # 0.3 under the case face and the tube's bottom
assert NECK_FLOOR_Z[0] - (BATT_Z[1]) >= 4.0, "neck floor must keep >= 4 mm over the pack"
assert NECK_FLOOR_X[0] <= -max(D.YAW_CASE_HOLES_IDLER) - NECK_PAD_R + 0.1, "aft pads must fit on the floor"
# head: a carrier bolted to the neck horn (4x M3x6 on the O14 BCD + the
# centre screw recess), carrying the Camera Module 3 (Wide) on its front face
HEAD_BASE_T = 4.0                             # horn plate thickness
HEAD_W, HEAD_D, HEAD_H = 62.0, 50.0, 56.0     # outer shell, rounded (organic)
HEAD_WALL = 2.0
CAM3_BOARD = (25.0, 24.0)                     # Camera Module 3 PCB (w x h)
CAM3_HOLES = (21.0, 12.5)                     # hole spacing (w x h), M2
CAM3_LENS_D = 10.0
CAM3_LENS_ABOVE_HOLES_CZ = 0.0                # lens centred between the holes (Wide: +0)
CAM_Z_ABOVE_HORN = 30.0                       # lens centre above the horn face
HEAD_CABLE_SLOT = (12.0, 4.0)                 # camera ribbon slot in the base (w x t)
NECK_ROM = ROM["neck"]
# world heights
NECK_HORN_Z = DECK_TOP_Z + NECK_HORN_FACE_Z
CAM_Z = NECK_HORN_Z + HEAD_BASE_T + CAM_Z_ABOVE_HORN
TOP_Z = NECK_HORN_Z + HEAD_BASE_T + HEAD_H

# ----------------------------------------------------------------------------
# masses for the rollup (g) -- estimates until the parts print and are weighed
# ----------------------------------------------------------------------------
PI4_MASS = 46.0
GD_MASS = 30.0
PWR_MASS = 60.0
CAM3_MASS = 4.0
WIRING_MASS = 40.0

# ============================================================================
# ARMS -- two 2-DOF arms (shoulder pitch + elbow), the get-up design decision
# of 2026-09-17 (docs/design-v6/getup-decision-2026-09-17.md section 1,
# docs/design-v6/study-shoulder-arms.md sections 4-7). NOTHING here is
# re-derived: the segment lengths, the DOF count, the aft mount and the
# hanging idle pose are the study's measured numbers. Everything below that
# is a CAD consequence of hanging a real STS3215 on a real deck, and every
# place the CAD had to DEVIATE from the plant is called out by name so the
# sim can be re-run against the as-drawn geometry.
#
# Plant config this mirrors: sim/getup_v6_shoulder.py CONFIGS
# ["top_elbow_16_16_aft"] = arms=True, arm_len=0.16, arm_elbow=True,
# arm_fore_len=0.16, arm_shoulder_x=-0.05, arm_z=0.079.
# ============================================================================
ARM_UPPER = 160.0        # shoulder axis -> elbow axis (plant arm_len 0.16).
ARM_FORE = 160.0         # elbow axis -> hand centre (plant arm_fore_len 0.16).
                         # 0.32 m end-to-end is the MEASURED reach threshold:
                         # 0.30 (15+15) never stands, 0.32 does. Do not shorten.
ARM_SHOULDER_X = -50.0   # aft mount (plant arm_shoulder_x = -0.05). This is
                         # the fix for the hanging arm walking into its own
                         # leg: 7327 arm-vs-leg contacts at the default -0.02
                         # mount, 31 here (study section 5). Do not move it forward.

# --- the shoulder servo's pose: LYING FORE-AFT, WRAPPED BY THE TORSO -------
# Round 4 stood the servo ON END on the deck lid (case length vertical) in a
# bracket bolted down with four M2.5 self-taps, hanging 21.7 mm past the deck
# edge. Tom, 2026-09-19: *"looks like the arms are just bolted on. Aside from
# being brittle, it looks ugly. We should rotate the servo bodies 90deg and
# incorporate them into the torso, then put the head above them, so they look
# like real shoulders"* ... *"and put the shoulder joint in the same plane as
# the hips."*
#
# The case is rotated 90 deg ABOUT ITS OWN OUTPUT AXIS. The axis is still
# lateral (+-Y, horn OUTBOARD) -- it has to be for a sagittal-plane shoulder,
# which is why SV_CASE_T (34.70) still runs along Y and why NOTHING about the
# arm LINKS changes. What changes is which of the other two case dimensions
# stands up:
#     round 4:  case LENGTH (45.22) vertical, axis SV_AXIS_FROM_OUT_END above
#               the case's lower END -> a tower standing on the lid
#     round 5:  case WIDTH  (24.72) vertical, axis SV_WID/2 above the case's
#               lower LONG FACE, case LENGTH running FORE-AFT
# The servo now lies along the top of the torso like a scapula instead of
# standing on it, and with ARM_SHOULDER_X = 0 its footprint is
# x -35.11..+10.11 (cable end AFT) -- the SAME x band the neck servo already
# occupies (NECK_WELL_X -35.41..+10.41). The three servos at the top of the
# torso line up in one transverse block, and shoulder_girdle_v6 is the single
# printed part that wraps all three.
ARM_SHOULDER_X = 0.0     # "the same plane as the hips": directly above the hip
                         # yaw axis, not 50 mm aft. This undoes round 4b's aft
                         # mount, whose ONLY job was keeping the hanging arm
                         # clear of the swinging leg -- so it was re-measured,
                         # not assumed. See ARM_REST below and
                         # docs/design-v6/shoulder-girdle.md section 2.
GIRDLE_FLOOR = 4.0       # bay floor under the servo's lower long face. Same
                         # 4.0 the round-4 cradle used, and it is what keeps
                         # the whole girdle FLAT-BOTTOMED at the deck plane --
                         # the part prints base-down, so nothing may hang below
                         # z = 0 (see the module docstring's print block).
ARM_AXIS_Z = GIRDLE_FLOOR + D.SV_WID / 2                                  # 16.36 above the deck top
ARM_SHOULDER_Z = DECK_TOP_Z + ARM_AXIS_Z                                  # 476.63
ARM_ELBOW_Z = ARM_SHOULDER_Z - ARM_UPPER                                  # 316.63
ARM_HAND_Z = ARM_ELBOW_Z - ARM_FORE                                       # 156.63
# DEVIATION 1 (shoulder height), unchanged in kind from round 4 and barely
# changed in size: the plant put the shoulder 79.0 mm above the yaw axis. The
# CAD deck top is 73.80 above it, and a real case lying on a 4 mm floor puts
# its axis 16.36 higher still -> 90.16, i.e. +11.2. (Round 4 was +8.9. The
# extra 2.3 mm is the difference between resting on the case's END and resting
# on its long FACE.) Measured at the as-drawn height: the walk gate config
# `r5_girdle_ondeck` uses arm_z = 0.09016 exactly, and passes 4/4.
ARM_SHOULDER_ABOVE_YAW = ARM_SHOULDER_Z - HIP_YAW_Z                       # 90.16
ARM_SHOULDER_Z_SIM = 79.0    # what the get-up was measured at (m*1e3, above yaw)
# The servo's fore-aft footprint, in the pelvis frame, with the CABLE end AFT.
# Aft on purpose: the Pi and the General Driver are both in the aft half of
# the housing, so the lead runs the short way; and it puts the case's mass
# behind the joint, which is the direction the arm swings to push.
ARM_CASE_X = (ARM_SHOULDER_X - D.SV_AXIS_FROM_REAR,
              ARM_SHOULDER_X + D.SV_AXIS_FROM_OUT_END)                    # -35.11..+10.11

# --- the arm plane, and why it is where it is ------------------------------
# Round 4 derived ARM_Y from the Pi slide slot. Round 5 derives it from the
# DECK EDGE, because the rotated case is no longer over the lid at all: it
# lies OUTBOARD of the housing skin, and the girdle's inboard wall has to fit
# in between with a driver's worth of nothing in it. Chain, outward from the
# skin -- every step is a real thickness, none of it is chosen:
GIRDLE_SKIN_AIR = 1.24                                   # wall inner face off the skin
GIRDLE_WALL_Y0 = HOUSING_HW + GIRDLE_SKIN_AIR            # 62.50
GIRDLE_WALL_T = D.GRIP_PLATE_T_IDLER                     # 3.00
ARM_SEAT_Y = GIRDLE_WALL_Y0 + GIRDLE_WALL_T              # 65.50 seat face (case lands here)
ARM_SERVO_MID_Y = ARM_SEAT_Y + D.GRIP_SEAT_CLR - D.SV_IDLER_CASE_FACE     # 80.40 case mid-plane
ARM_CASE_Y1 = ARM_SERVO_MID_Y + D.SV_TOPFACE             # 97.75 case outboard (horn-side) face
ARM_HORN_FACE_Y = ARM_SERVO_MID_Y + D.SV_HORN_FACE       # 100.85 horn mounting face
GIRDLE_GRIP_T = D.GRIP_PLATE_T                           # 2.40 outboard grip plate
GIRDLE_Y1 = ARM_CASE_Y1 + GIRDLE_GRIP_T                  # 100.15 girdle's outer face
ARM_Y = ARM_HORN_FACE_Y + D.HORN_BOSS_H + D.PLATE / 2    # 103.35 the arm plane
ARM_Y_SIM = 80.35
# The grip plate is on the HORN (outboard) face, not the idler face round 4
# used, and that is an ACCESS result, not a preference: with the case lying
# against the torso there is GIRDLE_SKIN_AIR = 1.24 mm between the girdle's
# inboard wall and the housing skin, and no driver reaches into a 1.24 mm
# slot. The horn-side face is open air. Precedent: leg_link's own horn-side
# grip plate, with D.GRIP_HORN_RELIEF around the O19.6 case boss.
assert GIRDLE_Y1 < ARM_HORN_FACE_Y, \
    "the static grip plate must stay clear of the plane the ROTATING arm plate bolts to"
GIRDLE_ARM_CLR = ARM_HORN_FACE_Y - GIRDLE_Y1             # 0.70 mm of air, arm vs girdle
GIRDLE_WIDTH = 2 * GIRDLE_Y1                             # 200.30
assert GIRDLE_WIDTH <= D.BED, "the girdle must fit the print bed in one piece"
# The IDLER side has no screws for the same access reason, so the inboard wall
# is the case's only hold on that face. The shoulder servos go in WITHOUT their
# idler disc (Tom, 2026-10-24; the hip-yaw rule, docs/assembly.md 2: nothing
# rides that face), so the wall can bear on the bare case face: it keeps a hole
# for the free-hub post, which turns with the shaft, and four CRUSH PADS on its
# seat face take up the bay's GRIP_SEAT_CLR. The cheek's screws (below) push
# the case home onto them, so the case is clamped between the wall and the
# cheek and nothing rattles.
GIRDLE_HUB_CLR = 0.3                     # free-hub post: radial air in its hole (the yaw ceiling's)
GIRDLE_PAD_H = 0.40                      # crush pad, proud of the seat face
GIRDLE_PAD_W = 1.2                       # its base across the pad; 0.4 flat crest
GIRDLE_PAD_L = 2.0                       # its length up the seat face
GIRDLE_PAD_CRUSH = GIRDLE_PAD_H - D.GRIP_SEAT_CLR        # 0.25 interference with the case face
assert 0.15 <= GIRDLE_PAD_CRUSH <= 0.35, \
    "crush pads must bite, but the cheek's four screws have to be able to squash them"
# The servo cannot DROP into its bay (Tom, 2026-11-01: "impossible to insert a
# servo into their slots due to the conformal features"): everything it has on
# both faces -- the O19.6 output boss and the horn-side rib outboard, the
# back-cover platform and the free-hub post inboard -- stands proud ALONG THE
# AXIS into a closed pocket of a full-height wall. So the servo goes in along
# its own axis, from outboard, and the outboard grip plate is its own print,
# the SHOULDER CHEEK, offered on the same axis once the servo is home and
# screwed to four lugs on the pod's end walls.
GIRDLE_CHEEK_SCREW_DX = 2.8      # cheek screw centre, outboard of the bay's end (x): 1.78 of lug
                                 # between its pilot and the bay
GIRDLE_CHEEK_EDGE = 0.6          # cheek edge past those screws' countersink mouths
GIRDLE_CHEEK_CLR = 0.2           # cheek in its rebate, each end
GIRDLE_RIM_W = 1.6               # the rebate's rims: the pod boxes the cheek in x, not its screws
GIRDLE_LUG_D = 7.5               # lug depth inboard of the cheek's seat plane
GIRDLE_CHEEK_PILOT_DEPTH = 6.0   # M2.5x8 flat head through the 2.4 cheek: 5.6 of thread in the lug
# DEVIATION 2 (lateral): the plant hung the arm at 80.35. 103.35 here, +23.0.
# Round 4 was +7.7 and it was forced by the Pi slot; this one is forced by the
# deck edge (above) -- and it is ALSO what the walk gate wants once the
# shoulder comes forward to x = 0, so the structural number and the measured
# one agree instead of fighting. See docs/design-v6/shoulder-girdle.md.

# --- the arms' rest pose ---------------------------------------------------
# Folded (Tom, 2026-10-06): the shoulder 15 deg FORWARD and the elbow folded
# 95 deg, so the forearm points forward and 20 deg up. The arm actuators are
# not in the walk timeline; this is what they are commanded to whenever they
# are not doing something else (standing, walking), and the plant's qpos0.
# Chosen by sweep (every leg joint through its full ROM, one at a time as
# check_assembly_v6 does, plus a walking grid hip roll +-15 x hip pitch
# -45..30 x knee 0..70; docs/design-v6/arm_rest_search_2026-10-06.txt):
#   shoulder 0..+60 (down or back), elbow -90..-100: the forearm sits at the
#     hip yoke's height and an outward hip roll past ~30 deg drives the yoke,
#     the pitch servo and the thigh into it (up to 12000 mm3);
#   shoulder -10: 99 mm3 at full roll; -12.5: clear by 2.65 mm;
#   shoulder -15 .. -35: clear, by >= 7.4 mm (a bounding-box floor; the CAD
#     gate measures -15 / -95 at >= 8.55 mm); the walking grid by >= 6.0 mm.
# -15 is the smallest forward lean with the full margin, which keeps the arms'
# mass forward shift smallest (+69 mm per arm, about +7 mm on the robot's
# CoM); -95 leaves 5 deg to the elbow's -100 limit.
ARM_REST_SHOULDER = -15.0   # deg (+ = backward, 0 = straight down)
ARM_REST_ELBOW = -95.0      # deg (- = folded, the forearm swinging forward)
ARM_REST = (ARM_REST_SHOULDER, ARM_REST_ELBOW)

# --- the arm links --------------------------------------------------------
# Section: an open C -- back web + two side rails, opening FORWARD (+x), like
# leg_link_v6 and for the same reason: it prints on its back (model +X up, the
# leg link's proven "the filament runs the length of the leg" orientation),
# and in that orientation a
# front plate is a flat ceiling spanning the full tine-to-tine width. The load
# that matters here is bending in the sagittal plane, which the C carries in
# its rails; peak measured joint torque is 1.59 N-m (shoulder) / 1.18 (elbow).
ARM_WEB_X = (-15.16, -12.76)     # back web: bed face .. inner face (WEB_GAP off
                                 # the gripped case's -12.36, same as leg_link)
ARM_FRONT_X = 12.0               # rails' front edge at a joint (leg_link's
                                 # fork-arm bound; the pads need x -10..+10)
ARM_TIP_X = 5.0                  # rails' front edge at the far end of a shaft.
                                 # The bending moment in a 2-link arm loaded at
                                 # the hand falls off linearly toward the tip, so
                                 # the section depth does too: ARM_FRONT_X at the
                                 # loaded end, ARM_TIP_X at the free one. Free in
                                 # print (x is the print HEIGHT here, so a varying
                                 # x-extent is an up-facing slope, never an
                                 # overhang) and it is 20 % of the link's mass.
ARM_RAIL_T = D.WALL              # 2.6 rail thickness in y. In the jog the rails
                                 # run at ~30 deg, so ~2.25 perpendicular -- still
                                 # 5 perimeters at a 0.4 nozzle.
# upper-arm shaft, local y (0 == the arm plane). The INBOARD bound is not a
# free number and never was: the shaft sweeps past the shoulder mount every
# time the arm swings, so it is derived FROM the mount's outer face with
# ARM_SHAFT_CLR of air. Round 4 quoted -3.5 against a bracket whose outer
# limit was 83.0; round 5's girdle reaches GIRDLE_Y1 = 100.15 against an arm
# plane of 103.35, and -3.5 put the shaft 0.30 mm INSIDE it -- which is
# exactly what check_assembly_v6's `arm_upper vs shoulder_girdle_v6` row
# caught (0.47 mm3 of overlap at shoulder +55 deg).
# --- the head: the arm's SECTION runs to the shoulder, it does not flatten --
# Tom, 2026-09-21, selecting the upper arm's outboard head face in FreeCAD:
# "the highlighted face seems very brittle, let's reinforce that" ... and then,
# on being shown a merely thicker plate: "not quite what I had in mind. Let's
# continue the thickness of the upper arm all the way to the shoulder, using a
# box structure on 3 sides, with the outward side open for screw access."
#
# He is right twice over. The head WAS brittle, and thickening the plate was
# the wrong fix. The head is a SINGLE-SIDED plate on the shoulder horn -- there
# is no idler-side tine and there cannot be one (the servo's idler face looks
# inboard at the torso) -- so one plate carries a 320 mm arm. In its own plane
# that is easy (1.59 N-m peak against Z = 369 mm3). About X -- a sideways force
# at the hand, the robot falling onto the arm, a hand catching -- the flat
# 3 mm plate had Z = 41 mm3, so 20 N at the hand was ~157 MPa in a ~50 MPa
# material. It snaps.
#
# Measured (the arithmetic is in docs/design-v6/shoulder-girdle.md section 9):
#     flat plate, D.PLATE 3.0      Z =  41 mm3     157 MPa    <- what was there
#     plate thickened to 6.0       Z = 163 mm3      39 MPa    <- rejected
#     the SHAFT's own box section  Z = 583 mm3      11 MPa    <- this
# A thicker slab only moves material away from ONE face. The shaft's section
# already puts flanges at BOTH y extremes and joins them with the aft web, and
# carrying that section up to the shoulder instead of collapsing it into a
# plate is 14.3x the flat plate for less material than the 6 mm slab.
#
# WHICH three sides is a PRINT result, not a choice. The arm prints web-face-
# down (RY_XUP, model +X up -- the orientation that puts the filament along the
# arm; see arm_v6's print block). A FRONT wall in that orientation is a 9 mm
# unsupported ledge at the top of the print -- the same "flat ceiling spanning
# tine to tine" finding that made leg_link_v6 an open C. So the three sides are
# the three the shaft already has -- aft web + inboard flange (the horn plate)
# + outboard flange -- opening FORWARD, and the head simply stops being an
# exception to the rest of the arm.
# ...open at the FRONT, with an END WALL -- the leg link's section (Tom,
# 2026-10-07: the leg links dropped their enclosed box to minimise bridging;
# "consider the same approach" for the upper arm). A front wall joining the
# flanges is, in RY_XUP, a ceiling at the top of the print: a 6.4 x 48 mm
# bridge over a 23.5 mm cavity (check_printability's CEILING finding). The
# flanges are tied instead by a plate in the X-Y plane just below the access
# bore (ARM_HEAD_WALL_Z), web to front, inboard flange to outboard flange,
# which prints as a wall rising off the bed. The only opening on the side
# facing away from the body is still the screw-access bore.
#
# The outboard flange keeps its front strip ahead of the bore, so the flange
# stays a closed ring round it. The strip's inner face is the bore's flat
# roof, and it cannot sit further aft than this: the forward disc screw's O5.7
# head reaches x = 7 + 2.85 = 9.85, so the bore has to stay open to there.
ARM_HEAD_FRONT_CLR = 0.95
ARM_HEAD_BORE_ROOF_X = D.BCD / 2 + D.M3_HEAD_D / 2 + ARM_HEAD_FRONT_CLR  # 10.80
ARM_HEAD_FRONT_X = ARM_HEAD_BORE_ROOF_X + D.WALL                         # 13.40
# The opening on the side away from the body: one bore through the OUTBOARD
# flange on the shoulder axis. r >= 9.85 to pass the button heads; and r is
# capped from above too, because the bore's teardrop roof ends against the
# flange's front strip, leaving a flat bridge 2*(r*sqrt2 - BORE_ROOF_X) wide
# that has to stay under BRIDGE_OK (8 mm). 10.3 -> 7.5 mm.
ARM_HEAD_ACCESS_R = 10.3
assert ARM_HEAD_ACCESS_R > D.BCD / 2 + D.M3_HEAD_D / 2, \
    "the head's access bore must clear the four M3 button heads"
assert 2 * (ARM_HEAD_ACCESS_R * 2 ** 0.5 - ARM_HEAD_BORE_ROOF_X) < 8.0, \
    "the access bore's roof, truncated by the flange's front strip, would be an unbridgeable span"
# The head's end wall: just below the bore (and so below the lowest disc
# screw's head, z -9.85), out of the screws' and the driver's path.
ARM_HEAD_WALL_CLR = 0.5
ARM_HEAD_WALL_Z = (-ARM_HEAD_ACCESS_R - ARM_HEAD_WALL_CLR - LL_WALL_T,
                   -ARM_HEAD_ACCESS_R - ARM_HEAD_WALL_CLR)               # (-13.2, -10.8)
assert ARM_HEAD_WALL_Z[1] < -(D.BCD / 2 + D.M3_HEAD_D / 2), \
    "the head's end wall sits on the lowest disc screw's head"
# The head's glued insert (arm_v6.arm_head_insert_v6, issue #199). Tom,
# 2026-11-02: the horn plate is "a single pane of plastic connecting to the
# servo that's unsecured on two sides" -- its front and top edges are free, so
# the head twists and the arm wobbles -- "build a small insert to glue in to
# close those sides. Make sure there's a lip to guide placement." The insert
# fills the C between the two flanges along the head's front and top (and both
# chamfers), outside the access bore's cylinder, and glues to both flanges'
# inner faces, the web and the end wall. A lip round its outer edge laps the
# horn plate's front and top edges: that edge face is the stop that seats it.
# It is a separate print because, in RY_XUP, the closing wall is the
# unbridgeable ceiling described above; printed flat, it is a plain prism.
ARM_INSERT_GLUE = 0.15        # per side, insert to each flange's inner face (a glue line)
ARM_INSERT_SEAT_CLR = 0.2     # insert to the web's inner face and the end wall's top
ARM_INSERT_BORE_R = ARM_HEAD_ACCESS_R + 0.2   # 10.5: keeps the driver's path and the heads clear
ARM_INSERT_LIP = 1.2          # lip thickness, proud of the head's front / top edge faces
ARM_INSERT_LIP_Y0 = -D.PLATE / 2 + 0.2        # -1.3: 0.2 short of the horn plate's horn face
ARM_INSERT_FRONT_X0 = 6.0     # below the axis the insert closes the front only, x >= this
assert ARM_INSERT_BORE_R > D.BCD / 2 + D.M3_HEAD_D / 2 + 0.5, \
    "the head insert sits on a disc screw's head"

ARM_SHAFT_CLR = 1.5
ARM_SHAFT_Y = (GIRDLE_Y1 + ARM_SHAFT_CLR - ARM_Y, 10.5)     # (-1.70, 10.5)
assert ARM_Y + ARM_SHAFT_Y[0] >= GIRDLE_Y1 + 1.0, \
    "the upper arm's shaft sweeps into the girdle"
ARM_FORE_SHAFT_HY = 8.0          # forearm shaft half width (nothing inboard to dodge)
# The elbow servo's CASE rides the upper arm, running up it from the elbow
# axis (output end 10.11 below the axis, cable end 35.11 above); the forearm
# forks round its two discs. The upper arm's grip channel is leg_link's
# turned end for end, so every leg-link number anchored to the gripped axis
# carries over with its sign flipped, measured UP from the elbow axis.
ARM_JOG_Z = (-ARM_UPPER - D.GRIP_BOT + 16.0, -ARM_UPPER - D.GRIP_BOT)   # (-108, -124)
                                 # upper arm: shaft -> grip channel, widening
                                 # band; ends at the grip's cable-end edge
ARM_CABLE_WINDOW_Z = (-ARM_UPPER - LL_CABLE_WINDOW_Z[1], -ARM_UPPER - LL_CABLE_WINDOW_Z[0])  # (-123, -112)
ARM_CABLE_WINDOW_Y = (-3.0, 6.0) # inside the widening web at its narrow end (y -5.7 at z -112)
# the bottom END WALL of the upper arm's open span: 2 mm past the cable
# window, as on the leg link, so the lead leaves through the web below it
ARM_LOW_WALL_Z = (-ARM_UPPER - LL_TOP_WALL_Z[1], -ARM_UPPER - LL_TOP_WALL_Z[0])        # (-110, -107.6)
ARM_FORE_JOG_Z = (-24.0, -52.0)  # forearm: fork tines -> shaft, narrowing band
# the forearm's END WALL, where its fork tines end. At the elbow's fold limit
# the servo case reaches 14.7 mm below the elbow axis inside the fork and the
# upper arm's grip plates 15.5 mm (x <= ARM_FRONT_X); both pass above it.
ARM_FORE_WALL_Z = (ARM_FORE_JOG_Z[0] - LL_WALL_T, ARM_FORE_JOG_Z[0])     # (-26.4, -24.0)
ARM_HAND_R = 12.0                # hand knuckle radius == the plant's hand sphere
                                 # (12 mm, friction 1.0 0.02 0.001). BARE PETG here;
                                 # the robustness sweep covered mu 0.3-1.0, 6/6.
ARM_EDGE_R = 3.0                 # outer vertical edge fillet ("no sharp corners")
# each arm link's side, L or R, debossed in its outboard rail's outer face:
# a vertical wall in print, upright when the arm hangs. Toward the distal end,
# where the rail's bending moment is lower; the 2.6 rail keeps 2.0 behind it.
ARM_LABEL_H = 8.0
ARM_LABEL_DEPTH = 0.6
ARM_LABEL_X = -4.0               # centre: mid-rail (bed face -15.16, front >= 6.6 there)
ARM_LABEL_Z_UPPER = -92.0        # upper arm: on the shaft, above the jog (-108)
ARM_LABEL_Z_FORE = -125.0        # forearm: on the shaft, above the hand (r 12 at -160)
ARM_R16_BUFFER = 1.0             # how far the forearm's fork web stands off the
                                 # elbow servo's output-end corners (r = hypot(
                                 # SV_WID/2, SV_AXIS_FROM_OUT_END) = 15.97 -- the
                                 # "r 16 rule" leg_link's check_r16 guards). The
                                 # forearm turns ABOUT the case, so a web that
                                 # crosses that circle is an interference, not a
                                 # clearance question: see arm_v6._elbow_fork.

# Declared ROM. The plant's ranges are shoulder -90..200 and elbow -150..150;
# the CAD elbow is limited by the forearm's fork meeting the upper arm's grip
# channel, which cad/v6/check_assembly_v6.py measures. The get-up only ever
# uses shoulder 90 -> 0 and elbow -90 -> 0, and the fold-up reaches shoulder 180.
# Sign: + about +Y, so + shoulder swings the arm BACKWARD, 0 = hanging down.
ARM_ROM = {"shoulder": (-90.0, 200.0), "elbow": (-100.0, 10.0)}
ARM_ROM_SIM = {"shoulder": (-90.0, 200.0), "elbow": (-150.0, 150.0)}

# --- deck interface -------------------------------------------------------
# The girdle bolts down with M2.5 self-taps into blind pilots in the 5 mm
# deck (2.05 dia x 4.5 deep from the deck top) -- the same interface the neck
# collar was drawn with. WHERE they go is not a drawing decision: the deck
# here is cut by the Pi slide slot (x -51.76..-37.76, |y| <= 45), the battery
# aperture (x -36.51..+10.41, |y| < 54.66), the General Driver lead slot and
# the R3 top fillet, and a 4.5 mm pilot in the wrong place is a hole into the
# battery bay. Every position below was found by PROBING the real pelvis solid
# on a grid and is re-verified on every build by
# shoulder_girdle_v6.check_deck_pilots().
#
# What survives the probe is one continuous strip either side -- y 55..59, the
# deck's edge beam over the housing side wall -- plus the solid land forward
# of the battery aperture (x >= +10.5). So the girdle bolts on two long rails
# and one forward beam, which is also exactly the load path the arm wants.
#
# (The probe also found a PRE-EXISTING defect it was not looking for: all four
# of neck_collar.py's own flange pilots, (-42.01, +-19.26) and (+17.01,
# +-19.26), are 100 % outside the deck solid -- the aft pair lands in the Pi
# slide slot, the forward pair in the GD lead slot. The collar has nothing to
# bite. The girdle absorbs the collar and replaces those four with the
# verified set below; docs/design-v6/shoulder-girdle.md section 6.)
ARM_PILOT_D = 2.05
ARM_PILOT_DEPTH = 4.5
# 2026-09-24 correction: the first cut also put pilots at (14, +-20),
# (14, +-40) and (-32, +-57). All six were BURIED -- under the clavicle beam,
# the aft tie and the trapezius webs (12..31 mm of material), with only a
# O2.9 clearance bore above each seat, so no flat-head could ever reach its
# pilot. Every pilot now sits on the open rail strip, BETWEEN the two web
# bands (aft tie x -36..-31, clavicle x 10.61..16), where nothing but the
# 4 mm rail is above it and a 7 mm driver clears the pod's inboard wall.
GIRDLE_RAIL_PILOT_X = (-27.0, -18.0, -9.0, 0.0, 6.0)   # +6 not +8: a 7 mm driver at +8 clips the clavicle web
GIRDLE_RAIL_PILOT_Y = 57.0        # between the aperture edge (54.66) and the
                                  # deck's R3 top fillet (starts at 58.26)
GIRDLE_PILOT_XY = [(x, s * GIRDLE_RAIL_PILOT_Y) for x in GIRDLE_RAIL_PILOT_X for s in (1, -1)]

# --- what the pair costs --------------------------------------------------
ARM_SERVO_COUNT = 4      # 2 per arm: shoulder pitch + elbow, both STS3215
SERVO_MASS_3215_ARM = None   # see parts_v6 rollup; kept out of the servo count
                             # dicts so the default (armless) rollup is unchanged

# ----------------------------------------------------------------------------
# sanity: the sim plant (sim/gen_plant_v6.py DesignParams) must agree
# ----------------------------------------------------------------------------
SIM_EXPECT = dict(hip_sep=HIP_SEP / 1e3, thigh=THIGH / 1e3, shank=SHIN / 1e3,
                  d_ankle=ANKLE_PITCH_TO_ROLL / 1e3, roll_h=ANKLE_ROLL_Z / 1e3,
                  foot_len=FOOT_L_LEN / 1e3, foot_w=FOOT_W / 1e3, foot_toe=FOOT_TOE / 1e3,
                  foot_y_off=FOOT_Y_OFF / 1e3, batt_layer_h=BATT_LAYER / 1e3,
                  d_yaw_roll=-CARRIER_ROLL_AXIS / 1e3)

if __name__ == "__main__":
    print(f"deck bottom {DECK_BOT_Z:.1f}, deck top {DECK_TOP_Z:.1f}, neck horn {NECK_HORN_Z:.1f}, "
          f"camera {CAM_Z:.1f}, top {TOP_Z:.1f} mm above ground")
    print(f"housing {HOUSING_LEN:.1f} x {2*HOUSING_HW:.1f}, x {HOUSING_X[0]:.1f}..{HOUSING_X[1]:.1f}")
    print(f"ankle roll z {ANKLE_ROLL_Z:.2f}, pitch z {ANKLE_PITCH_Z:.2f}, knee {KNEE_Z:.2f}, hip pitch {HIP_PITCH_Z:.2f}")
    print("sim expects", SIM_EXPECT)
