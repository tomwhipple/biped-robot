"""Parametric MJCF generator for the v6 body: 6 DOF per leg (hip yaw / roll /
pitch, knee, ankle pitch, ankle ROLL), 12 STS3215-class servos.

Why this exists (docs/archive/2026-09-13-lessons-learned-walking.md, docs/design-stage-
simulation-gates.md): the 10-DOF body has no ankle roll, so a planted foot
pins the pelvis level and the centre of mass cannot be put over one foot from
rest. The v6 design adds the ankle roll and is sized here BEFORE any CAD, so
the Gate A-D questions ("can this body stand on one foot with margin, with
this servo, at this cadence?") are answered on the kinematics and the servo
envelope, not on a policy.

Everything is a parameter (DesignParams). Masses are ESTIMATES until CAD
exists: servos at their catalogue mass in their real case envelope at the
real place in the chain (this is 55-60 % of the robot and dominates the
inertia), printed parts as lumped boxes at the masses the current parts
weigh, battery/board at catalogue mass. sim/build_v6_inertia.py builds the
CAD-inertial plant from the exported STLs instead.

Conventions walker_env, env_mjx and the tools rely on: +X forward, +Y left, torso freejoint, joint names
{L,R}_{hip_yaw,hip_roll,hip_pitch,knee,ankle,ankle_roll}, sim-negative knee =
human flexion (axis 0 -1 0), 8 pad spheres per sole as the only ground
contact, non-colliding L_sole/R_sole reference boxes, enumerated inter-leg
contact pairs, IMU site + torso_up/torso_pos sensors.

The output is this lumped-mass plant, never the committed
build/v6/sim/bimo_biped_v6ar.xml unless -o names it: that one is the dressed plant
sim/build_v6_inertia.py --write generates, and a test compares it byte for byte.

    .venv/bin/python sim/gen_plant_v6.py                 # -> build/v6/sim/bimo_biped_v6ar_lumped.xml
    .venv/bin/python sim/gen_plant_v6.py --knee bwd -o /tmp/bwd.xml
    .venv/bin/python sim/gen_plant_v6.py --set hip_sep=0.070 thigh=0.11 -o /tmp/x.xml
    .venv/bin/python sim/gen_plant_v6.py --measured-stops -o /tmp/meas.xml   # MEASURED_STOPS (2026-11-02)
"""
from __future__ import annotations

import argparse
import dataclasses
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_NAME = "bimo_biped_v6ar_lumped.xml"   # not the dressed plant's name: build/v6/sim will hold that one too

# STS3215 / STS3250 case (cad/common/dimensions.py, STEP-measured): 45.22 long x
# 24.72 wide x 34.70 across the output axis; output axis 10.11 from the
# output end, centred in the width.
SV_LEN, SV_WID, SV_T = 0.04522, 0.02472, 0.03470
SV_AXIS_OUT = 0.01011   # output axis -> the output END of the case (dimensions.SV_AXIS_FROM_OUT_END)
SV_AX_OUT = 0.01011


@dataclasses.dataclass
class DesignParams:
    # ---- kinematics (m) ---------------------------------------------------
    hip_sep: float = 0.084       # leg centre-to-centre (v5: 0.066). Narrower = less roll torque
                                 # (sweep), but the swing foot drifts ~13 mm inward under roll
                                 # sag/play and landed ON the stance foot at a 12 mm gap; 84 gives
                                 # a 24 mm gap and a 32 mm battery channel between the yaw servos
    d_yaw_roll: float = 0.04511  # hip yaw horn face -> hip roll axis: the v6 carrier
                                 # (dimensions_v6.CARRIER_ROLL_AXIS: v5's 40.11 + a 5 mm spacer)
    d_roll_pitch: float = 0.050  # hip roll axis -> hip pitch axis (yoke pair)
    thigh: float = 0.110         # hip pitch -> knee (v5: 0.090; longer = lower joint rates for the same step)
    shank: float = 0.110         # knee -> ankle pitch (v5: 0.090)
    d_ankle: float = 0.058       # ankle pitch axis -> ankle roll axis (the pitch servo HANGS
                                 # below its axis like every other joint; 50 = the hip's
                                 # ROLL_TO_PITCH, so the ankle link is a short leg_link)
    roll_h: float = 0.01836      # ankle roll axis above the sole bottom: 4 mm plate + 12.36
                                 # (axis centred in the 24.72 case width) + 2 mm silicone sole
    foot_len: float = 0.130
    foot_w: float = 0.084        # sole width; with foot_y_off the inboard half is 23.5 mm
                                 # (inner gap 37 mm), the outboard half 60.5 mm
    foot_toe: float = 0.075      # ankle axis -> toe edge (heel = len - toe)
    foot_r: float = 0.014        # corner radius (pad octagon like v5)
    foot_y_off: float = 0.0185   # sole centreline OUTBOARD of the ankle roll axis (m):
                                 # an asymmetric sole with more width outside the ankle,
                                 # because the open-loop walk's failure direction is outward
    sole_pads: str = "edge"      # the 8 floor-contact pads: "edge" = the inscribed octagon
                                 # of the rounded-rect sole; "flat" = 4 on the corner arcs +
                                 # 4 inner, so a flat-loaded foot's yaw friction is a flat
                                 # sole's (measured_sole, docs/design-v6/2026-11-04-sole-friction.md)
    sole_pad_r_mean: float = 0.042  # "flat": the pads' mean distance from the sole centre (m)
    pad_friction: tuple = (1.0, 0.02, 0.001)  # sliding, torsional (m), rolling: the pad class
    pad_priority: int = 0        # > 0: the pad's friction wins over the floor's (MuJoCo geom
                                 # priority) instead of the pair's elementwise MAX
    knee: str = "fwd"            # "fwd" = human knee, "bwd" = bird knee, "both" =
                                 # double-jointed: the CAD ROM in both directions
    # ---- joint ranges (deg) ----------------------------------------------
    yaw_range: float = 45.0      # stop AND policy range. NOT a stop on the robot: free to +-86.7
                                 # (2026-11-02), the CAD has a constant 1.8 mm gap (MEASURED_STOPS)
    # JOINT STOPS vs POLICY RANGES (2026-10-11, Tom: "make sure the servo limits are correct for the
    # physical design and not set too conservatively"): every joint's MJCF range is the CAD envelope
    # (cad/v6/dimensions_v6.ROM / ARM_ROM -- the mechanical stop); the actuator ctrlrange stays the
    # TRAINING range (walker_env.policy_range: moving it rescales every trained policy's actions), so
    # existing policies command what they always did and the physics stops where the metal does.
    hip_roll_add: float = 30.0   # adduction (toward the other leg) -- policy range
    hip_roll_abd: float = 45.0   # abduction -- policy range
    hip_roll_phys: float = 55.0  # the stop both ways (dimensions_v6.ROM["hip_roll"]; the legs meet
                                 # before it in adduction, which the collision pairs model).
                                 # The robot went outward to 57.7 free (2026-11-02; CAD 0.5 mm at 55)
    ankle_phys: float = 40.0     # ankle pitch "stop" (dimensions_v6.ROM["ankle_pitch"]). NOT a stop:
                                 # +-40 is a design range -- the CAD has 32 mm clear at 76 and the
                                 # robot went to +-78 free both legs (2026-11-02, MEASURED_STOPS)
    elbow_phys: tuple = (-100.0, 10.0)   # dimensions_v6.ARM_ROM["elbow"] (the fork meets the grip channel)
    shoulder_phys: tuple = (-20.0, 270.0)   # dimensions_v6.ARM_ROM["shoulder"]: stop AND ctrlrange. Was
                                            # -90..200; 2026-12-18 (#417) the forward get-up needs 255. The
                                            # servo's tick window is centred on 125 (dimensions_v6
                                            # ARM_SERVO_CENTER, walker_env/env_mjx _TICK_CENTER_DEG)
    hip_pitch_range: tuple = (-120.0, 90.0)   # stop AND policy range. The thigh's front wall meets the roll
                                              # flange from -118.4 (dimensions_v6.ROM), but that is first touch,
                                              # not the stop: the robot's hard stop is -125.1 L / -123.6 R, and
                                              # backward it went +104.8 (L, light touch) -- 2026-11-02
    knee_flex: float = 130.0     # flexion travel (either direction); 95 -> 130 with the leg-link relief cuts (cad/v6, 2026-09-14);
                                 # CAD hard limit ~132, the robot flexed to 130.4 free (2026-11-02)
    knee_hyper: float = 5.0      # hyperextension cap (modelling cap, v5) -- a POLICY cap: the v6 knee
                                 # hyperextends to 93.8 on the robot (2026-11-02; CAD 95, knee_back)
    knee_back: float = 95.0      # CAD ROM the OTHER way (cad/v6/dimensions_v6.ROM["knee"]
                                 # is (-95, +130) with + = human flexion), used by knee="both"
    ankle_range: float = 45.0    # ankle pitch +/- (the policy range; the joint stop is min(this, ankle_phys))
    ankle_roll_range: float = 25.0   # the roll servo case sweep under the ankle link (cad/v6/dimensions_v6.py).
                                     # A stop on the OUTER-edge-up side only: the roll and pitch servo
                                     # cases meet at 27.9 L / 26.9 R on the robot (CAD: 1.05 mm at 25);
                                     # inner edge up is free past 46 (2026-11-02, MEASURED_STOPS)
    # ---- MEASURED stops (2026-11-02, hw_sessions/2026-11-02/NOTES.md "ROM pass 3": every
    # v6 leg joint swept both ways on the robot, guarded, hanging; CAD-probed at the same
    # angles). None everywhere = the joint stop is the field above, which is what
    # bimo_biped_v6legs.xml / bimo_biped_v6ar.xml carry, byte for byte. Set together by
    # measured_stops() below for the *_meas plants; the POLICY ranges (the
    # ctrlranges) stay those plants' effective ones -- see measured_stops().
    yaw_phys: float | None = None          # hip yaw stop +/-; None = yaw_range
    hip_pitch_phys: tuple | None = None    # hip pitch stop (lo, hi); None = hip_pitch_range
    knee_flex_phys: float | None = None    # knee flexion stop; None = knee_flex
    ankle_ctrl: float | None = None        # ankle pitch POLICY range +/-; None = ankle_range
    ankle_roll_phys: tuple | None = None   # ankle roll stop (outer edge up, inner edge up), deg
                                           # magnitudes; L = (-inner, +outer), R = (-outer, +inner)
                                           # (+ roll lifts the L foot's outer edge). None = +-ankle_roll_range
    # ---- masses (kg) ------------------------------------------------------
    servo_mass: float = 0.055    # STS3215; STS3250 = 0.0745
    m_pelvis: float = 0.174      # v7 torso print (CAD 2026-09-14 final: 174.2 g)
    m_carrier: float = 0.0175    # yaw carrier (PRINT_LIST)
    m_hip_yokes: float = 0.030   # yoke_roll + yoke_pitch (v5 L_hip 29.6 g)
    m_leg_link: float = 0.027    # leg_link_v6 (CAD 2026-09-14: 26.7 g)
    m_ankle_link: float = 0.009  # ankle_link (CAD 2026-09-14: 8.9 g)
    m_foot: float = 0.071        # foot_v6 47 g + sole 23 g (CAD 2026-09-14; generator estimate -- build_v6_inertia weighs the CAD)
    m_battery: float = 0.170     # 3S 2200-2600 mAh class LiPo (150-190 g)
    m_board: float = 0.030       # General Driver 65x65
    m_wiring: float = 0.030      # leads, ties, switch
    payload_ref: float = 0.0     # Pi + camera volume reserved; mass via DR
    arms: bool = False           # get-up study: two 1-DOF stub arms (shoulder pitch, STS3215) on
                                 # the deck sides, rigid links with a rubber tip
    arm_len: float = 0.20
    arm_mass: float = 0.020      # printed link + tip
    arm_shoulder_x: float = -0.02
    arm_z: float | None = None   # mount height above the torso origin (yaw axis); None = deck top
                                 # (shoulders, the 09-14 study); 0.0 = housing bottom / hip level
    arm_elbow: bool = False      # 2-DOF arm: a second STS3215 at the elbow, forearm arm_fore_len
    arm_fore_len: float = 0.12
    arm_abd: bool = False         # get-up study round 4 (09-16, top-of-torso shoulders): a
                                  # THIRD DOF, proximal to the shoulder pitch -- ab/adduction,
                                  # axis X like hip_roll, so the arm can swing OUT to the side
                                  # before pitching fore/aft. Same sign convention as hip_roll:
                                  # + = abduction (away from centreline) on the LEFT arm.
                                  # One more STS3215 per arm.
    arm_abd_add: float = 20.0    # adduction limit (deg, toward centreline)
    arm_abd_abd: float = 100.0   # abduction limit (deg, away from centreline / out to the side)
    arm_shoulder_y_extra: float = 0.0   # extra lateral offset beyond the torso-hugging default (m)
    arm_fore_mass: float | None = None   # forearm printed-link mass; None = 0.6 * arm_mass (rounds 1-4)
    arm_girdle: bool = False      # round 5b (2026-09-24): the AS-DRAWN shoulder
                                  # (cad/v6/shoulder_girdle_v6.py). The shoulder
                                  # servo is fixed in the girdle, so its 55 g box
                                  # belongs to the TORSO, not to the swinging
                                  # arm (rounds 1-4 hung it on the arm body, which
                                  # put its mass in the arm's swing inertia); and
                                  # the girdle itself -- 84 g, 200 mm wide, the
                                  # shoulder pods that meet the floor first when
                                  # the robot lies supine -- was not in the plant
                                  # at all. Adds the girdle box + both shoulder
                                  # servo boxes to the torso. Needs arm_cad_servos.
    m_girdle: float = 0.084       # shoulder_girdle_v6 print (CAD 2026-09-24: 84.0 g)
    arm_hold: float = 0.0         # deg: the shoulders' REST pose, i.e. the joint's
                                  # qpos0 (+ = back). The arm body is authored
                                  # rotated back by this much with the joint's ref
                                  # at the same angle, so the joint angle keeps its
                                  # meaning (0 = hanging) while a reset or an env's
                                  # default pose (walker_env reads qpos0) holds the
                                  # arm here. The robot rests folded, shoulder
                                  # -15 (cad/v6/dimensions_v6.ARM_REST); 0 = the
                                  # plants every study so far was run on.
    arm_elbow_hold: float = 0.0   # deg: the elbows' REST pose (qpos0), authored the
                                  # same way as arm_hold (the forearm body rotated,
                                  # the joint's ref at the same angle; 0 = straight,
                                  # - = folded forward). dimensions_v6.ARM_REST: -95.
    arm_cad_servos: bool = False  # round 5 (2026-09-19): place the arm's servo
                                  # BOXES where cad/v6/arm_v6.py actually draws
                                  # them, instead of the round-2 placeholder.
                                  # The placeholder put BOTH servo boxes half a
                                  # case INBOARD of their joint and CENTRED on
                                  # the axis. The CAD elbow servo is centred on
                                  # the ARM PLANE (the upper arm FORKS round it,
                                  # arm_v6.arm_upper_v6) and HANGS below the
                                  # elbow axis (case bottom 10.11 mm below it,
                                  # SV_AXIS_FROM_OUT_END) -- i.e. ~20 mm further
                                  # OUTBOARD and ~12 mm lower than the plant
                                  # modelled. That box is the arm geometry that
                                  # reaches the thigh, so the placeholder made
                                  # the forearm collide with the leg far more
                                  # than the drawn one does. Default False so
                                  # every round 1-4 number stays reproducible.
    arm_elbow_servo_upper: bool = False  # 2026-10-07 (cad/v6/arm_v6.py): the elbow
                                  # servo's CASE rides the UPPER arm, running up
                                  # it from the elbow axis (centre 12.5 mm ABOVE
                                  # the axis, on the arm plane), and the forearm
                                  # forks round its discs. Its 55 g box moves
                                  # from the forearm body to the arm body. Needs
                                  # arm_cad_servos. Default False so every round
                                  # 5 number stays reproducible.
    tail: bool = False           # kangaroo tail: one STS3215 (pitch) at the housing rear, a rod
    tail_len: float = 0.20       # with a rubber tip; 0 deg = straight back, + = tip up
    tail_x: float = -0.062       # root x (behind the deck's aft edge -0.058)
    tail_z: float = 0.0          # root height above the torso origin (yaw axis)
    tail_mass: float = 0.030     # printed rod + tip
    tail_rest: float = 0.0       # deg; the rod is MODELLED at this angle so joint 0 = rest (walk study: -90 = hanging)
    skid: bool = False           # a rigid curved sole under/behind the pelvis
                                 # that the seated body rests on instead of the
                                 # thigh tops; lets the legs reposition under a
                                 # braced torso. Modelled as a rounded shell.
    skid_len: float = 0.11       # fore-aft extent of the skid contact patch (m)
    skid_bot: float = 0.0        # height of the skid's bottom REL to the torso
                                 # origin (yaw axis); 0 = at hip-yaw level
    skid_x: float = -0.02        # fore-aft centre of the skid patch (m; - = aft)
    skid_w: float = 0.10         # width (m)
    skid_mass: float = 0.030     # print mass (kg)
    # ---- pelvis skid ALIAS (no-appendage study, PR #64): the PR's static
    # feasibility scripts (getup_v6_seated_feas / getup_v6_rise_feas /
    # getup_v6_bumper / getup_v6_skid_rise / getup_v6_rockrise /
    # getup_v6_toesweep) use the synonym `skid_h` ("skid bottom height BELOW
    # the yaw axis", the same geometry as `skid_bot` with opposite sign). The
    # capsule plant is unchanged; the alias is resolved once in
    # `sim/skid_alias.replace_skid_h` (the only translation point).
    fall_collision: bool = True  # torso, head, links, feet collide with the FLOOR (contype 2),
    self_collide: bool = False   # OPT-OUT self-collision: every solid part collides with
                                 # every other, except same-body and parent<->child pairs
                                 # (MuJoCo excludes those automatically). The default plant
                                 # is the opposite -- opt-IN, via the enumerated <pair> list
                                 # below -- and that is why part overlaps kept being found
                                 # one at a time: of 62 geoms only 8 are NAMED, so the 28
                                 # servo cases and electronics could never appear in a pair
                                 # list at all and nothing could ever stop them. Measured:
                                 # 107 of 300 random in-ROM poses have an overlap the
                                 # enumerated list cannot see. Off by default so every
                                 # existing study keeps the plant it was run on.
    ankle_servos_in_shank: bool = False   # study variant: parallel-linkage ankle --
                                           # both ankle servos ride at the top of the
                                           # shank, the ankle joints are driven through
                                           # links (modelled: same joints, servo mass
                                           # moved up, linkage lumps at the ankle)
    m_linkage: float = 0.015     # per ankle DOF: rod ends + link + lever
    # ---- side-mounted / "bird" leg study (2026-09-16, Option 1: "legs on the
    # SIDES, frog/bird style") ----------------------------------------------
    hip_z: float = 0.0           # height of the hip YAW axis ABOVE the torso
                                 # origin, in the torso's own local frame. The
                                 # torso's own internal geometry (deck/housing/
                                 # battery/head, everything _torso()/_head()
                                 # place) is UNCHANGED in that local frame --
                                 # only the leg's mount point and the torso's
                                 # world height (so the leg still reaches the
                                 # floor) move. hip_z > 0 therefore pulls the
                                 # existing torso block DOWN relative to the
                                 # hip line: part of it now hangs BELOW the
                                 # hips (a frog/bird "belly" between the legs)
                                 # and part stays above (mass, head). 0.0 =
                                 # today's body (hips at the torso's bottom
                                 # edge). Combine with a wider hip_sep to put
                                 # the hip axis outboard of the torso's own
                                 # side wall (deck_w/2).
    # ---- horizontal "bird" torso (2026-09-16, Option 1 round 2) -----------
    # The root torso body/freejoint, both hip yaw axes, the IMU site and the
    # hip-yaw servo CASE geoms all stay exactly where they are today (so
    # standing == hips vertical still holds and walker_env/v6_kin's "torso
    # origin" convention is untouched). Everything ELSE that _torso() places
    # for torso_v7 (deck, housing, battery, Pi, driver, power, wiring) plus
    # _head() moves into one fixed child body, torso_block, at the SAME local
    # coordinates as before (nothing about their own formulas changes) --
    # only torso_block's own pos/orientation changes where that whole group
    # sits and points.
    torso_pitch: float = 0.0     # deg, rotation of torso_block about its own
                                 # Y axis. 0 = today's vertical stack (also
                                 # the only value with an identity torso_block
                                 # transform, so the default plant is emitted
                                 # WITHOUT the wrapper body -- byte-identical
                                 # XML, verified). 90 = the stack lies fore-
                                 # aft: local +Z (the old "up", where the head
                                 # sits) becomes world +X (forward), local +X
                                 # (the old fore-aft depth, 110 mm) becomes
                                 # vertical (the body's height), local Y
                                 # (width, 118 mm) is unchanged.
    torso_block_x: float = 0.0   # world X (root-torso frame) of torso_block's
                                 # own origin (i.e. where "torso origin" USED
                                 # to sit) relative to the hip line
    torso_block_z: float = 0.0   # same, world Z
    torso_round: bool = False    # replace the deck+housing boxes with ONE
                                 # capsule (axis along torso_block's local Y,
                                 # radius = half the local-X depth) -- "a bird
                                 # body is not a box": a flat-bottomed box
                                 # will not roll onto its side, a round belly/
                                 # back might. Same total mass as the two
                                 # boxes it replaces (m_pelvis).
    # ---- flat "bird" body, round 3 (2026-09-17, Tom: "a flattened body,
    # parallel to the ground ... closer to the original bimo inspiration" --
    # the-bimo-project hip-head biped: a payload pod sitting ON the hips, no
    # tall torso, no separate head). Replaces the WHOLE torso_v7 stack + head
    # with ONE flat slab, centred on the hip line (hip_z = slab mid-height,
    # so "standing == hips vertical" and the root frame/IMU/sensors are
    # untouched, same as the horizontal-torso machinery above -- but this
    # slab needs no rotation wrapper: it is authored flat in the root frame
    # directly, local X = length (fore-aft), Y = width, Z = height).
    bird_body: bool = False
    bird_L: float = 0.20         # slab length (fore-aft), the old stack's
                                 # "height" folded flat -- camera on the +X face
    bird_W: float = 0.14         # slab width
    bird_H: float = 0.055        # slab height (thin, "flattened")
    # ---- torso geometry (m) ----------------------------------------------
    deck_x: tuple = (-0.058, 0.052)
    deck_w: float = 0.118
    deck_t: float = 0.005
    housing_h: float = 0.043     # yaw axis -> deck bottom (v5: 0.0428)
    # ---- torso v7 (2026-09-13, Tom: full Pi 4B, taller torso, head on a
    # yaw servo). torso_v7=True raises the deck by a transverse battery layer
    # above the yaw cells, stands the Pi 4B on the aft wall and the General
    # Driver on the front wall, and adds a neck STS3215 + head above the deck.
    torso_v7: bool = True
    batt_layer_h: float = 0.031  # battery layer between the yaw cells and the deck
    m_pi4: float = 0.066         # Pi 4B 46 g + heatsink/standoffs 20 g
    m_power: float = 0.060       # 3S protection/UPS module + 5 V buck + leads
    m_neck_servo: float = 0.055  # STS3215
    m_head: float = 0.039        # head 34.7 g + Camera Module 3 (CAD 2026-09-14)
    head_h: float = 0.050        # neck horn face -> head CoM
    head: bool = True            # False = no neck servo, neck joint/actuator, head or camera
                                 # (the legs-only as-built body, 2026-10-24); a battery /
                                 # Pi / power module of mass 0 is left out of the plant too

    @property
    def z_hip_pitch_above_sole(self) -> float:
        return self.roll_h + self.d_ankle + self.shank + self.thigh

    @property
    def z_yaw_above_sole(self) -> float:
        return self.z_hip_pitch_above_sole + self.d_roll_pitch + self.d_yaw_roll

    @property
    def deck_bot(self) -> float:
        """deck underside above the torso origin (yaw axis)."""
        return self.housing_h + (self.batt_layer_h if self.torso_v7 else 0.0)

    @property
    def knee_range(self) -> tuple[float, float]:
        # axis is (0 -1 0): negative q = human flexion
        if self.knee == "fwd":
            return (-self.knee_flex, self.knee_hyper)
        if self.knee == "bwd":
            return (-self.knee_hyper, self.knee_flex)
        if self.knee == "both":
            # the joint as the CAD actually allows it, both ways: human
            # flexion to -knee_flex, backward to +knee_back. No modelling cap.
            return (-self.knee_flex, self.knee_back)
        raise ValueError(self.knee)

    def summary(self) -> str:
        return (f"hip_sep {1e3*self.hip_sep:.0f}  thigh {1e3*self.thigh:.0f}  "
                f"shank {1e3*self.shank:.0f}  d_ankle {1e3*self.d_ankle:.0f}  "
                f"foot {1e3*self.foot_len:.0f}x{1e3*self.foot_w:.0f}  knee {self.knee}  "
                f"{('torso v7 (Pi 4B + head)  ' if self.head else 'torso v7 (control board only: no pack, Pi, head)  ') if self.torso_v7 else ''}"
                f"{f'arms {1e3*self.arm_len:.0f}+{1e3*self.arm_fore_len:.0f} mm (shoulder + elbow), at rest shoulder {self.arm_hold:g} / elbow {self.arm_elbow_hold:g} deg  ' if self.arms and self.arm_elbow else ''}"
                f"yaw axis {1e3*self.z_yaw_above_sole:.0f} mm, deck top "
                f"{1e3*(self.z_yaw_above_sole+self.deck_bot+self.deck_t):.0f} mm"
                f"{', joint stops MEASURED on the robot 2026-11-02 (policy ranges unchanged)' if self.measured else ''}")

    @property
    def measured(self) -> bool:
        """any joint stop taken from the 2026-11-02 robot measurement (measured_stops)"""
        return any(v is not None for v in (self.yaw_phys, self.hip_pitch_phys, self.knee_flex_phys,
                                           self.ankle_ctrl, self.ankle_roll_phys))


# The v6 legs' joint stops as MEASURED on the robot, 2026-11-02 (hw_sessions/2026-11-02/
# NOTES.md, "ROM pass 3": every leg joint, both directions, guarded sweeps, robot hanging,
# sim angle conventions; the CAD probed at the same angles agrees with every row). deg.
#                 measured (L / R)                         CAD                       stop chosen
#  hip yaw        free to +85.9..86.7 / -86.5..86.7         no stop (1.8 mm, constant) +-90  (no stop: just past the travel seen)
#  hip roll       outward >= 57.7 (L; R start offset 51.3)  0.5 mm clear at 55         +-58  (inward: the legs meet first, the pairs model it)
#  hip pitch      fwd STOP -125.1 / -123.6                  wall meets flange -118.4   -124  (the mean hard stop)
#                 back +104.8 light touch (L) / free +84 (R) clear to 90               +104
#  knee           flexion >= 130.4                          hard ~132                  -132
#                 hyperextension >= 93.8                    95                         +95   (unchanged: knee_back)
#  ankle pitch    free to +-78 both legs (sweep ceiling)    no stop (+-40 is a design  +-80
#                                                           range, 32 mm clear at 76)
#  ankle roll     outer edge up: STOP +27.9 L / -26.9 R     cases meet 25 (1.05 mm) .. 27.9 (overlap)   27.5 outer
#                 inner edge up: free to -46.4 L / +46.5 R  7 mm clear at 46.5          50 inner
# Ankle roll is asymmetric per side: L (-50, +27.5), R (-27.5, +50). One magnitude for both
# legs (the parts are a mirrored pair; the 1 deg L/R spread is calibration), which also
# keeps the plant mirror-symmetric (sim/mjx/mirror.py checks mirrored ranges).
MEASURED_STOPS = dict(
    yaw_phys=90.0, hip_roll_phys=58.0, hip_pitch_phys=(-124.0, 104.0), knee_flex_phys=132.0,
    ankle_range=80.0, ankle_phys=80.0,        # the joint is min(ankle_range, ankle_phys); ankle_ctrl below
    ankle_roll_phys=(27.5, 50.0),
    # the POLICY range (walker_env.policy_range): ctrlrange == what the plant before this one
    # effectively trained in. The old plants' ankle ctrlrange is +-45 over a +-40 stop, so
    # within-stops gave +-40 and plain +-45; here the stop is +-80, so the ctrlrange says +-40
    # outright and plain == within-stops == +-40. Every other ctrlrange is untouched (yaw +-45,
    # hip roll -30..45 / -45..30, hip pitch -120..90, knee -130..5, ankle roll +-25), and each
    # lies inside its new stop, so within-stops changes nothing either.
    ankle_ctrl=40.0)


def measured_stops(p: DesignParams | None = None) -> DesignParams:
    """p with the joint stops measured on the robot on 2026-11-02 (MEASURED_STOPS)
    and the policy ranges (ctrlranges) the old plants effectively train in.

    The action map under ctrl_within_stops (and plain, which now equals it) is
    therefore identical to bimo_biped_v6legs.xml's under ctrl_within_stops: a
    checkpoint trained there warm-starts here with the same joint targets.
    ctrl_physical is NOT preserved -- its policy range IS the joint range, which
    this plant widens -- so physical-mode runs stay on the old plants."""
    return dataclasses.replace(p or DesignParams(), **MEASURED_STOPS)


# The sole friction MEASURED on the robot on 2026-11-04 (hw_sessions/2026-11-04, one foot
# clamped, the other at half weight ~7.5 N on the bench board): the foot SLIDES at mu ~0.45-0.55
# (hip roll outward, no stick-slip) and ROTATES under hip yaw with no measurable grip (<= ~0.1-0.15
# N m, both feet). The edge octagon at mu 1 / torsion 0.02 grips ~0.66 N m. The measured sole:
#   - mu 0.5, torsional 0 (a 3 mm pad has no yaw brake of its own);
#   - pad priority 1, so the pad's friction IS the contact's: the floor (1.0) and everything
#     else that meets it (fallcol, servo boxes) keep theirs, and only the foot contact changes;
#   - "flat" pads: 4 on the sole outline at the corner arcs (the support polygon stays ~the
#     sole's) + 4 inner, mean radius 0.042 m, the yaw lever of a uniformly loaded flat sole.
# docs/design-v6/2026-11-04-sole-friction.md; sim/sole_friction.py reproduces the bench test.
MEASURED_SOLE = dict(sole_pads="flat", sole_pad_r_mean=0.042, pad_friction=(0.5, 0.0, 0.001),
                     pad_priority=1)


def measured_sole(p: DesignParams | None = None) -> DesignParams:
    """p with the sole friction measured on the robot on 2026-11-04 (MEASURED_SOLE)."""
    return dataclasses.replace(p or DesignParams(), **MEASURED_SOLE)


def _pad_friction(p) -> str:
    """the pad class's friction attribute, spelled as the plants have always spelled 1 0.02 0.001"""
    return " ".join(f"{v:g}" for v in p.pad_friction)


def _pad_priority(p) -> str:
    return f' priority="{p.pad_priority}"' if p.pad_priority else ""


def _fc(p) -> str:
    return 'class="fallcol" ' if p.fall_collision else ''


def _selfaff(p) -> int:
    """conaffinity for the solid parts. 0 = they meet the floor but never each
    other (opt-in collision, the enumerated <pair> list decides). 2 = they meet
    each other too, and MuJoCo excludes same-body and parent<->child pairs by
    itself -- so a part added later is collided by default rather than only if
    somebody remembers to list it. The floor is unaffected either way: it is
    contype 1 / conaffinity 3, and 3 & 2 is still non-zero."""
    return 2 if p.self_collide else 0


def _f(x: float) -> str:
    return f"{x:.5f}".rstrip("0").rstrip(".") if abs(x) > 1e-9 else "0"


def _dg(x: float) -> str:
    """a joint-range number in degrees: whole degrees exactly as the plants
    have always spelled them ({x:.0f}), a fractional measured stop (27.5) as is."""
    return f"{x:.0f}" if float(x).is_integer() else f"{x:g}"


def joint_stops(p: DesignParams, side: str) -> dict:
    """joint -> (lo, hi) deg: the MJCF joint range (the mechanical stop) of
    each leg joint on `side`. The actuator ctrlranges (the policy ranges) are
    build_xml's; the two differ wherever a plant splits them."""
    kr = p.knee_range
    flex = p.knee_flex if p.knee_flex_phys is None else p.knee_flex_phys
    # the knee's STOP: a human ("fwd") knee also bends backward to knee_back in the CAD
    # (dimensions_v6.ROM["knee"] = (-95, +130), + = flexion); the policy range keeps kr
    kj = (-flex, p.knee_back) if p.knee == "fwd" else kr
    yaw = p.yaw_range if p.yaw_phys is None else p.yaw_phys
    ank = min(p.ankle_range, p.ankle_phys)
    if p.ankle_roll_phys is None:
        ar = (-p.ankle_roll_range, p.ankle_roll_range)
    else:
        outer, inner = p.ankle_roll_phys
        ar = (-inner, outer) if side == "L" else (-outer, inner)
    return {
        "hip_yaw": (-yaw, yaw),
        "hip_roll": (-p.hip_roll_phys, p.hip_roll_phys),
        "hip_pitch": tuple(p.hip_pitch_range if p.hip_pitch_phys is None else p.hip_pitch_phys),
        "knee": kj,
        "ankle": (-ank, ank),
        "ankle_roll": ar,
    }


def _pads(p: DesignParams, side: str) -> str:
    """8 pad spheres on the inscribed octagon of the rounded-rect sole, sole
    bottom at foot-frame z = -roll_h (== v5 convention: r 3 mm, centre 3 mm up).
    The sole centreline sits foot_y_off OUTBOARD of the ankle roll axis."""
    r = 0.003
    zc = -p.roll_h + r
    x_heel = -(p.foot_len - p.foot_toe)
    x_toe = p.foot_toe
    hw = p.foot_w / 2
    cr = p.foot_r
    yo = p.foot_y_off if side == "L" else -p.foot_y_off
    if p.sole_pads == "flat":
        # 4 pads on the outline, at the 45 deg points of the corner arcs, and 4 inner ones on
        # the same diagonals, placed so the 8 pads' mean distance from the sole centre is
        # sole_pad_r_mean: a flat-loaded foot (equal pad loads) resists yaw like a flat sole.
        cx = (x_heel + x_toe) / 2
        dx, dy = (x_toe - x_heel) / 2 - cr * (1 - math.sqrt(0.5)), hw - cr * (1 - math.sqrt(0.5))
        r_out = math.hypot(dx, dy)
        k = (2 * p.sole_pad_r_mean - r_out) / r_out
        assert 0 < k < 1, f"sole_pad_r_mean {p.sole_pad_r_mean} out of reach (corner pads at {r_out:.4f})"
        pts = [
            ("hl", cx - dx, +dy), ("hr", cx - dx, -dy),
            ("hil", cx - k * dx, +k * dy), ("hir", cx - k * dx, -k * dy),
            ("til", cx + k * dx, +k * dy), ("tir", cx + k * dx, -k * dy),
            ("tl", cx + dx, +dy), ("tr", cx + dx, -dy),
        ]
    else:
        assert p.sole_pads == "edge", p.sole_pads
        pts = [
            ("hl", x_heel, +hw - cr), ("hr", x_heel, -(hw - cr)),
            ("hol", x_heel + cr, +hw), ("hor", x_heel + cr, -hw),
            ("tol", x_toe - cr, +hw), ("tor", x_toe - cr, -hw),
            ("tl", x_toe, +hw - cr), ("tr", x_toe, -(hw - cr)),
        ]
    return "\n".join(
        f'              <geom name="{side}_pad_{n}" class="pad" pos="{_f(x)} {_f(y + yo)} {_f(zc)}"/>'
        for n, x, y in pts)


def _shank_ankle_servos(p: DesignParams, side: str) -> str:
    """parallel-ankle study variant: both ankle servos stacked in the shank just
    below the knee servo (cases side by side across the shank), driving the
    ankle through links (not modelled as geometry)."""
    if not p.ankle_servos_in_shank:
        return ""
    sv = p.servo_mass
    z1 = -(SV_LEN - SV_AX_OUT) - 0.004 - SV_WID / 2      # below the knee servo case
    return (f'              <geom class="servo" type="box" pos="0.004 0.009 {_f(z1)}" size="{_f(SV_WID/2)} {_f(SV_T/4)} {_f(SV_LEN/2*0.55)}" mass="{sv}"/>\n'
            f'              <geom class="servo" type="box" pos="0.004 -0.009 {_f(z1)}" size="{_f(SV_WID/2)} {_f(SV_T/4)} {_f(SV_LEN/2*0.55)}" mass="{sv}"/>')


def _leg(p: DesignParams, side: str) -> str:
    s = +1.0 if side == "L" else -1.0
    y = s * p.hip_sep / 2
    # hip roll: + rotates the toe toward robot LEFT (v5 convention), so on the
    # LEFT leg + is abduction, on the RIGHT leg + is adduction.
    if side == "L":
        roll_rng = (-p.hip_roll_add, p.hip_roll_abd)
    else:
        roll_rng = (-p.hip_roll_abd, p.hip_roll_add)
    js = {k: f"{_dg(lo)} {_dg(hi)}" for k, (lo, hi) in joint_stops(p, side).items()}
    sv = p.servo_mass
    servo_rgba = "0.22 0.23 0.27 1"
    link_rgba = "0.82 0.84 0.87 1"
    # servo half-sizes by output-axis direction
    # axis Y (pitch joints): thickness along Y, length along Z (axis 10.1 from
    # the output end), width along X
    sy = (SV_WID / 2, SV_T / 2, SV_LEN / 2)
    # axis X (roll joints in the hip carrier): thickness along X, length along Z
    sx_v = (SV_T / 2, SV_WID / 2, SV_LEN / 2)
    # axis X, lying ACROSS the foot: thickness along X, length along Y, width along Z
    sx_h = (SV_T / 2, SV_LEN / 2, SV_WID / 2)
    # axis Z (yaw): thickness along Z, length along X
    z_servo_case_dn = -(SV_LEN / 2 - SV_AX_OUT)   # case centre when the case hangs below the axis
    z_servo_case_up = +(SV_LEN / 2 - SV_AX_OUT)   # case centre when the case rises above the axis
    foot_cx = p.foot_toe - p.foot_len / 2
    foot_cy = p.foot_y_off if side == "L" else -p.foot_y_off
    sole_z = -p.roll_h
    return f"""
      <body name="{side}_hip_yaw" pos="0 {_f(y)} {_f(p.hip_z)}">
        <joint name="{side}_hip_yaw" axis="0 0 1" range="{js['hip_yaw']}"/>
        <!-- yaw carrier print + the hip ROLL servo riding in it (axis X) -->
        <geom type="box" pos="0 0 {_f(-p.d_yaw_roll/2)}" size="0.014 0.020 {_f(p.d_yaw_roll/2)}" mass="{p.m_carrier}" rgba="{link_rgba}" group="1"/>
        <geom class="servo" type="box" pos="0 0 {_f(-p.d_yaw_roll + z_servo_case_up)}" size="{_f(sx_v[0])} {_f(sx_v[1])} {_f(sx_v[2])}" mass="{sv}"/>
        <body name="{side}_hip" pos="0 0 {_f(-p.d_yaw_roll)}">
          <joint name="{side}_hip_roll" axis="1 0 0" range="{js['hip_roll']}"/>
          <!-- yoke_roll + yoke_pitch (the hip universal, 50 mm axis offset) -->
          <geom type="box" pos="0 0 {_f(-p.d_roll_pitch/2)}" size="0.0175 0.0125 {_f(p.d_roll_pitch/2)}" mass="{p.m_hip_yokes}" rgba="{link_rgba}" group="1"/>
          <body name="{side}_thigh" pos="0 0 {_f(-p.d_roll_pitch)}">
            <joint name="{side}_hip_pitch" axis="0 1 0" range="{js['hip_pitch']}"/>
            <!-- hip-pitch servo case sits in the thigh, axis at its upper end -->
            <geom class="servo" type="box" pos="0 0 {_f(z_servo_case_dn)}" size="{_f(sy[0])} {_f(sy[1])} {_f(sy[2])}" mass="{sv}"/>
            <geom {_fc(p)}type="box" pos="0 0 {_f(-p.thigh/2)}" size="0.012 0.019 {_f(p.thigh/2)}" mass="{p.m_leg_link}" rgba="{link_rgba}" group="1"/>
            <geom name="{side}_col_thigh" class="legcol" fromto="0 0 0 0 0 -0.030"/>
            <body name="{side}_shin" pos="0 0 {_f(-p.thigh)}">
              <joint name="{side}_knee" axis="0 -1 0" range="{js['knee']}"/>
              <geom class="servo" type="box" pos="0 0 {_f(z_servo_case_dn)}" size="{_f(sy[0])} {_f(sy[1])} {_f(sy[2])}" mass="{sv}"/>
              <geom name="{side}_shin_link" {_fc(p)}type="box" pos="0 0 {_f(-p.shank/2)}" size="0.012 0.019 {_f(p.shank/2)}" mass="{p.m_leg_link}" rgba="{link_rgba}" group="1"/>
              <geom name="{side}_col_shank" class="legcol" fromto="0 0 0 0 0 -0.030"/>
{_shank_ankle_servos(p, side)}
              <body name="{side}_ankle_blk" pos="0 0 {_f(-p.shank)}">
                <joint name="{side}_ankle" axis="0 1 0" range="{js['ankle']}"/>
                <!-- ankle-pitch servo case hangs below the axis inside the
                     ankle link (the hip's roll->pitch stack, upside down) -->
                {"" if p.ankle_servos_in_shank else f'<geom class="servo" type="box" pos="0 0 {_f(z_servo_case_dn)}" size="{_f(sy[0])} {_f(sy[1])} {_f(sy[2])}" mass="{sv}"/>'}
                <geom {_fc(p)}type="box" pos="0 0 {_f(-p.d_ankle/2)}" size="0.020 0.016 {_f(p.d_ankle/2)}" mass="{p.m_ankle_link if not p.ankle_servos_in_shank else p.m_ankle_link * 0.6 + p.m_linkage}" rgba="{link_rgba}" group="1"/>
                <geom name="{side}_col_ankle" type="box" pos="0 0 {_f(-p.d_ankle/2)}" size="0.021 0.017 {_f(p.d_ankle/2)}" contype="0" conaffinity="0" mass="0" group="4" rgba="0.85 0.35 0.25 0.3"/>
                <body name="{side}_foot" pos="0 0 {_f(-p.d_ankle)}">
                  <joint name="{side}_ankle_roll" axis="1 0 0" range="{js['ankle_roll']}"/>
                  <!-- ankle-ROLL servo lies across the foot, output axis X,
                       case bottom on the sole plate; the ankle link forks
                       onto its horn (front) and idler (rear) -->
                  {"" if p.ankle_servos_in_shank else f'<geom class="servo" type="box" pos="0 0 0" size="{_f(sx_h[0])} {_f(sx_h[1])} {_f(sx_h[2])}" mass="{sv}"/>'}
                  {f'<geom type="box" pos="0 0 0" size="0.010 0.015 0.008" mass="{p.m_linkage}" rgba="{link_rgba}" group="1"/>' if p.ankle_servos_in_shank else ""}
                  <geom name="{side}_foot_plate" {_fc(p)}type="box" pos="{_f(foot_cx)} {_f(foot_cy)} {_f(sole_z + 0.005)}" size="{_f(p.foot_len/2)} {_f(p.foot_w/2)} 0.003" mass="{p.m_foot}" rgba="0.30 0.31 0.34 1" group="1"/>
{_pads(p, side)}
                  <!-- reference sole (non-colliding; walker_env reads it) and
                       the full-footprint inter-foot collision proxy -->
                  <geom name="{side}_sole" type="box" pos="{_f(foot_cx)} {_f(foot_cy)} {_f(sole_z + 0.004)}" size="{_f(p.foot_len/2)} {_f(p.foot_w/2)} 0.004"
                        contype="0" conaffinity="0" group="3" mass="0" friction="1 0.02 0.001" condim="4"/>
                  <geom name="{side}_col_foot" type="box" pos="{_f(foot_cx)} {_f(foot_cy)} {_f(sole_z + 0.010)}" size="{_f(p.foot_len/2)} {_f(p.foot_w/2)} 0.010"
                        contype="0" conaffinity="0" group="3" mass="0" friction="1 0.02 0.001" condim="4"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>"""


def _torso_transform(p: DesignParams):
    """(tx, tz, pitch_deg, identity) for the torso_block/head_block wrapper.
    identity == True (torso_pitch/torso_block_x/torso_block_z all 0, the
    default) means the wrapper is skipped entirely and the block content is
    emitted flat, in the ORIGINAL 09-14 order -- byte-identical XML."""
    return p.torso_block_x, p.torso_block_z, p.torso_pitch, (
        p.torso_pitch == 0.0 and p.torso_block_x == 0.0 and p.torso_block_z == 0.0)


def _bird_body_torso(p: DesignParams) -> str:
    """round 3 (2026-09-17): ONE flat slab, parallel to the ground, centred
    on the hip line (slab mid-height == hip_z, so the root frame/IMU/sensors
    are untouched -- "standing == hips vertical" still holds, same invariant
    as the horizontal-torso machinery, but this shape needs no rotation
    wrapper: it is authored flat directly). Battery + Pi live inside it at
    mid-height; the pelvis print mass is the shell; the camera is on the
    FRONT (+X) face -- no separate head, no neck servo, the slab IS the head
    (the-bimo-project "hip-head biped" pod)."""
    yaw_case = (SV_LEN / 2, SV_WID / 2, SV_T / 2)
    hz = p.hip_z
    s = []
    s.append(f'      <!-- flat bird-body slab: {1e3*p.bird_L:.0f}x{1e3*p.bird_W:.0f}x{1e3*p.bird_H:.0f} mm, centred on the hip line -->')
    if p.torso_round:
        # one ellipsoid, same outer envelope as the box -- rounds every edge
        # (not just two, the way a capsule would), so it can roll onto any
        # face, not just tip over a flat bottom.
        s.append(f'      <geom name="bird_slab" {_fc(p)}type="ellipsoid" pos="0 0 {_f(hz)}" size="{_f(p.bird_L/2)} {_f(p.bird_W/2)} {_f(p.bird_H/2)}" mass="{p.m_pelvis}" rgba="0.82 0.84 0.87 1" group="1"/>')
    else:
        s.append(f'      <geom name="bird_slab" {_fc(p)}type="box" pos="0 0 {_f(hz)}" size="{_f(p.bird_L/2)} {_f(p.bird_W/2)} {_f(p.bird_H/2)}" mass="{p.m_pelvis}" rgba="0.82 0.84 0.87 1" group="1"/>')
    s.append(f'      <!-- battery + Pi at the slab mid-height -->')
    s.append(f'      <geom type="box" pos="{_f(-p.bird_L*0.22)} 0 {_f(hz)}" size="{_f(p.bird_L*0.20)} {_f(p.bird_W*0.28)} {_f(p.bird_H*0.35)}" mass="{p.m_battery}" rgba="0.15 0.35 0.75 1" group="1"/>')
    s.append(f'      <geom type="box" pos="{_f(p.bird_L*0.15)} 0 {_f(hz)}" size="{_f(p.bird_L*0.18)} {_f(p.bird_W*0.24)} {_f(p.bird_H*0.30)}" mass="{p.m_pi4}" rgba="0.1 0.5 0.2 1" group="1"/>')
    s.append(f'      <!-- hip YAW servos at the slab SIDES, mid-height -- the hip line IS the slab mid-height -->')
    for sgn in (1, -1):
        s.append(f'      <geom class="servo" pos="{_f(-(SV_LEN/2 - SV_AX_OUT))} {_f(sgn*p.hip_sep/2)} {_f(hz)}" size="{_f(yaw_case[0])} {_f(yaw_case[1])} {_f(yaw_case[2])}" mass="{p.servo_mass}"/>')
    s.append(f'      <!-- camera on the front face: the slab IS the head -->')
    s.append(f'      <geom type="box" pos="{_f(p.bird_L/2 - 0.004)} 0 {_f(hz)}" size="0.004 0.010 0.010" mass="0.003" rgba="0.1 0.1 0.1 1" group="1"/>')
    s.append(f'      <site name="camera" pos="{_f(p.bird_L/2)} 0 {_f(hz)}" size="0.003" rgba="0 1 0 0.6"/>')
    s.append(f'      <site name="imu" pos="{_f(p.bird_L/2 - 0.02)} 0 {_f(hz)}" size="0.004" rgba="1 0 0 0.6"/>')
    return "\n".join(s)


def _torso(p: DesignParams) -> str:
    if p.bird_body:
        return _bird_body_torso(p)
    d = p.deck_x
    deck_cx = (d[0] + d[1]) / 2
    deck_hx = (d[1] - d[0]) / 2
    zdeck = p.deck_bot + p.deck_t / 2
    yaw_case = (SV_LEN / 2, SV_WID / 2, SV_T / 2)
    yaw_z = p.housing_h - SV_T / 2 - 0.003 + p.hip_z   # tracks the leg's own
                                 # mount point (hip_z == 0 -> unchanged)
    s = []
    if not p.torso_v7:
        # legacy (non-v7) torso: unaffected by hip_z's horizontal-torso
        # siblings (torso_pitch/torso_block_x/torso_block_z/torso_round) --
        # nobody studies this path, keeping it flat avoids touching it at all
        s.append(f'      <!-- one-print pelvis: deck + housing walls -->')
        s.append(f'      <geom name="torso_deck" {_fc(p)}type="box" pos="{_f(deck_cx)} 0 {_f(zdeck)}" size="{_f(deck_hx)} {_f(p.deck_w/2)} {_f(p.deck_t/2)}" mass="{p.m_pelvis*0.5}" rgba="0.82 0.84 0.87 1" group="1"/>')
        s.append(f'      <geom name="torso_housing" {_fc(p)}type="box" pos="{_f(deck_cx)} 0 {_f(p.deck_bot/2)}" size="{_f(deck_hx*0.9)} {_f(p.deck_w/2 - 0.004)} {_f(p.deck_bot/2)}" mass="{p.m_pelvis*0.5}" rgba="0.82 0.84 0.87 0.25" group="1"/>')
        s.append(f'      <!-- hip YAW servos hang under the housing floor, horn down on the yaw axis -->')
        for sgn in (1, -1):
            s.append(f'      <geom class="servo" pos="{_f(-(SV_LEN/2 - SV_AX_OUT))} {_f(sgn*p.hip_sep/2)} {_f(yaw_z)}" size="{_f(yaw_case[0])} {_f(yaw_case[1])} {_f(yaw_case[2])}" mass="{p.servo_mass}"/>')
        s.append(f'      <geom type="box" pos="-0.010 0 0.018" size="0.031 0.016 0.013" mass="{p.m_battery}" rgba="0.15 0.35 0.75 1" group="1"/>')
        s.append(f'      <geom type="box" pos="{_f(d[0]+0.008)} 0 0.024" size="0.006 0.0325 0.020" mass="{p.m_board}" rgba="0.1 0.5 0.2 1" group="1"/>')
        s.append(f'      <geom type="box" pos="0.02 0 0.030" size="0.015 0.03 0.008" mass="{p.m_wiring}" rgba="0.3 0.3 0.3 0.4" group="1"/>')
        s.append(f'      <site name="imu" pos="{_f(d[0]+0.014)} 0 0.024" size="0.004" rgba="1 0 0 0.6"/>')
        s.append(f'      <body name="pi_bay" pos="0.028 0 {_f(p.housing_h + p.deck_t + 0.008)}">')
        s.append(f'        <geom type="box" size="0.033 0.016 0.008" mass="{p.payload_ref}" rgba="0.8 0.2 0.6 0.5" group="1"/>')
        s.append(f'      </body>')
        return "\n".join(s)

    tx, tz, pitch, identity = _torso_transform(p)
    if identity:
        # ---- v7, IDENTITY transform: the ORIGINAL 09-14 flat layout, byte-
        # for-byte, so the default plant is untouched. battery TRANSVERSE
        # above the yaw cells, Pi 4B vertical on the aft wall (85 across, 56
        # tall), General Driver vertical on the front wall, power module
        # under the deck beside the battery, neck servo + head on top.
        zb = p.housing_h + p.batt_layer_h / 2
        s.append(f'      <!-- one-print pelvis: deck + housing walls -->')
        s.append(f'      <geom name="torso_deck" {_fc(p)}type="box" pos="{_f(deck_cx)} 0 {_f(zdeck)}" size="{_f(deck_hx)} {_f(p.deck_w/2)} {_f(p.deck_t/2)}" mass="{p.m_pelvis*0.5}" rgba="0.82 0.84 0.87 1" group="1"/>')
        s.append(f'      <geom name="torso_housing" {_fc(p)}type="box" pos="{_f(deck_cx)} 0 {_f(p.deck_bot/2)}" size="{_f(deck_hx*0.9)} {_f(p.deck_w/2 - 0.004)} {_f(p.deck_bot/2)}" mass="{p.m_pelvis*0.5}" rgba="0.82 0.84 0.87 0.25" group="1"/>')
        s.append(f'      <!-- hip YAW servos hang under the housing floor, horn down on the yaw axis -->')
        for sgn in (1, -1):
            s.append(f'      <geom class="servo" pos="{_f(-(SV_LEN/2 - SV_AX_OUT))} {_f(sgn*p.hip_sep/2)} {_f(yaw_z)}" size="{_f(yaw_case[0])} {_f(yaw_case[1])} {_f(yaw_case[2])}" mass="{p.servo_mass}"/>')
        if p.m_battery > 0:
            s.append(f'      <!-- 3S 2200 mAh class pack, transverse, 105 x 36 x 26 -->')
            s.append(f'      <geom type="box" pos="-0.012 0 {_f(zb)}" size="0.018 0.0525 0.013" mass="{p.m_battery}" rgba="0.15 0.35 0.75 1" group="1"/>')
        if p.m_pi4 > 0:
            s.append(f'      <!-- Pi 4B on the aft wall: 85 across (y), 56 tall (z), 20 deep with heatsink -->')
            s.append(f'      <geom type="box" pos="{_f(d[0]+0.011)} 0 {_f(p.deck_bot/2 + 0.004)}" size="0.010 0.0425 0.028" mass="{p.m_pi4}" rgba="0.1 0.5 0.2 1" group="1"/>')
        s.append(f'      <!-- General Driver on the front wall: 65 x 65, 12 deep -->')
        s.append(f'      <geom type="box" pos="{_f(d[1]-0.009)} 0 {_f(p.deck_bot/2 + 0.004)}" size="0.007 0.0325 0.0325" mass="{p.m_board}" rgba="0.1 0.5 0.2 1" group="1"/>')
        if p.m_power > 0:
            s.append(f'      <!-- power: 3S protection / UPS module + 5 V buck, beside the pack -->')
            s.append(f'      <geom type="box" pos="0.024 0 {_f(zb)}" size="0.014 0.030 0.010" mass="{p.m_power}" rgba="0.6 0.3 0.1 1" group="1"/>')
        s.append(f'      <geom type="box" pos="0.0 0 {_f(p.deck_bot - 0.010)}" size="0.02 0.03 0.006" mass="{p.m_wiring}" rgba="0.3 0.3 0.3 0.4" group="1"/>')
        s.append(f'      <site name="imu" pos="{_f(d[1]-0.016)} 0 {_f(p.deck_bot/2 + 0.004)}" size="0.004" rgba="1 0 0 0.6"/>')
        # neck servo: axis Z, case above the deck, horn up (the head body itself is
        # emitted by _head() AFTER the legs, so the neck joint is LAST in qpos)
        zn = p.deck_bot + p.deck_t
        if p.head:
            s.append(f'      <!-- neck STS3215, axis Z, horn UP; the head yaws on it -->')
            s.append(f'      <geom class="servo" pos="{_f(-(SV_LEN/2 - SV_AX_OUT))} 0 {_f(zn + SV_T/2)}" size="{_f(yaw_case[0])} {_f(yaw_case[1])} {_f(yaw_case[2])}" mass="{p.m_neck_servo}"/>')
        s.append(f'      <body name="pi_bay" pos="{_f(d[0]+0.011)} 0 {_f(p.deck_bot/2 + 0.004)}">')
        s.append(f'        <geom type="box" size="0.002 0.002 0.002" mass="{p.payload_ref}" rgba="0.8 0.2 0.6 0.0" group="3"/>')
        s.append(f'      </body>')
        return "\n".join(s)

    # ---- v7, NON-identity transform (2026-09-16, Option 1 round 2, "bird
    # torso"): the hip yaw servo cases and the IMU site stay in the ROOT
    # torso frame exactly as above (same formulas); everything else that
    # used to be emitted flat here (deck+housing OR one round "belly"
    # capsule, battery, Pi, driver, power, wiring, neck servo, pi_bay) moves
    # into one fixed child body torso_block, at torso_block's OWN local
    # coordinates -- UNCHANGED formulas, only WHERE that whole group sits/
    # points (torso_block's pos/euler) is new. torso_block carries no joint
    # (rigidly welded), so this reordering has no qpos effect; _head() gets
    # the SAME transform in its own wrapper (build_xml), emitted after both
    # legs as always, so the neck_yaw qpos slot does not move either.
    zb = p.housing_h + p.batt_layer_h / 2
    s.append(f'      <!-- hip YAW servos hang under the housing floor, horn down on the yaw axis -->')
    for sgn in (1, -1):
        s.append(f'      <geom class="servo" pos="{_f(-(SV_LEN/2 - SV_AX_OUT))} {_f(sgn*p.hip_sep/2)} {_f(yaw_z)}" size="{_f(yaw_case[0])} {_f(yaw_case[1])} {_f(yaw_case[2])}" mass="{p.servo_mass}"/>')
    s.append(f'      <site name="imu" pos="{_f(d[1]-0.016)} 0 {_f(p.deck_bot/2 + 0.004)}" size="0.004" rgba="1 0 0 0.6"/>')
    b = []
    if p.torso_round:
        # ONE capsule replacing deck+housing, same total mass, axis along
        # torso_block's local Y (the width, unaffected by torso_pitch),
        # radius = half the local-X depth -- "a bird body is not a box": a
        # flat-bottomed box will not roll onto its side, a round belly/back
        # might.
        rad = deck_hx
        zc = p.deck_bot / 2
        b.append(f'        <geom name="torso_belly" {_fc(p)}type="capsule" fromto="{_f(deck_cx)} {_f(-p.deck_w/2)} {_f(zc)} {_f(deck_cx)} {_f(p.deck_w/2)} {_f(zc)}" size="{_f(rad)}" mass="{p.m_pelvis}" rgba="0.82 0.84 0.87 1" group="1"/>')
    else:
        b.append(f'        <geom name="torso_deck" {_fc(p)}type="box" pos="{_f(deck_cx)} 0 {_f(zdeck)}" size="{_f(deck_hx)} {_f(p.deck_w/2)} {_f(p.deck_t/2)}" mass="{p.m_pelvis*0.5}" rgba="0.82 0.84 0.87 1" group="1"/>')
        b.append(f'        <geom name="torso_housing" {_fc(p)}type="box" pos="{_f(deck_cx)} 0 {_f(p.deck_bot/2)}" size="{_f(deck_hx*0.9)} {_f(p.deck_w/2 - 0.004)} {_f(p.deck_bot/2)}" mass="{p.m_pelvis*0.5}" rgba="0.82 0.84 0.87 0.25" group="1"/>')
    if p.m_battery > 0:
        b.append(f'        <geom type="box" pos="-0.012 0 {_f(zb)}" size="0.018 0.0525 0.013" mass="{p.m_battery}" rgba="0.15 0.35 0.75 1" group="1"/>')
    if p.m_pi4 > 0:
        b.append(f'        <geom type="box" pos="{_f(d[0]+0.011)} 0 {_f(p.deck_bot/2 + 0.004)}" size="0.010 0.0425 0.028" mass="{p.m_pi4}" rgba="0.1 0.5 0.2 1" group="1"/>')
    b.append(f'        <geom type="box" pos="{_f(d[1]-0.009)} 0 {_f(p.deck_bot/2 + 0.004)}" size="0.007 0.0325 0.0325" mass="{p.m_board}" rgba="0.1 0.5 0.2 1" group="1"/>')
    if p.m_power > 0:
        b.append(f'        <geom type="box" pos="0.024 0 {_f(zb)}" size="0.014 0.030 0.010" mass="{p.m_power}" rgba="0.6 0.3 0.1 1" group="1"/>')
    b.append(f'        <geom type="box" pos="0.0 0 {_f(p.deck_bot - 0.010)}" size="0.02 0.03 0.006" mass="{p.m_wiring}" rgba="0.3 0.3 0.3 0.4" group="1"/>')
    zn = p.deck_bot + p.deck_t
    if p.head:
        b.append(f'        <geom class="servo" pos="{_f(-(SV_LEN/2 - SV_AX_OUT))} 0 {_f(zn + SV_T/2)}" size="{_f(yaw_case[0])} {_f(yaw_case[1])} {_f(yaw_case[2])}" mass="{p.m_neck_servo}"/>')
    b.append(f'        <body name="pi_bay" pos="{_f(d[0]+0.011)} 0 {_f(p.deck_bot/2 + 0.004)}">')
    b.append(f'          <geom type="box" size="0.002 0.002 0.002" mass="{p.payload_ref}" rgba="0.8 0.2 0.6 0.0" group="3"/>')
    b.append(f'        </body>')
    s.append(f'      <body name="torso_block" pos="{_f(tx)} 0 {_f(tz)}" euler="0 {pitch:.6g} 0">')
    s.extend(b)
    s.append(f'      </body>')
    return "\n".join(s)


def _arms(p: DesignParams) -> str:
    if not p.arms:
        return ""
    out = []
    zs = p.deck_bot - 0.015 if p.arm_z is None else p.arm_z
    if p.arm_girdle:
        # shoulder_girdle_v6 as one box: x -38.21..+16.0 about the shoulder
        # axis, out to 3.2 mm inboard of the arm plane (GIRDLE_Y1 100.15 vs
        # ARM_Y 103.35), from the deck top to the pod tops (axis + 14.96).
        _yo = p.deck_w / 2 + SV_T / 2 + 0.004 + p.arm_shoulder_y_extra - 0.0032
        _x0, _x1 = p.arm_shoulder_x - 0.03821, p.arm_shoulder_x + 0.016
        _z0, _z1 = p.deck_bot + p.deck_t, zs + 0.01496
        out.append(f'\n      <geom name="girdle" {_fc(p)}type="box" pos="{_f((_x0+_x1)/2)} 0 {_f((_z0+_z1)/2)}" '
                   f'size="{_f((_x1-_x0)/2)} {_f(_yo)} {_f((_z1-_z0)/2)}" mass="{p.m_girdle}" rgba="0.82 0.84 0.87 1" group="1"/>')
    for side, sgn in (("L", 1), ("R", -1)):
        y = sgn * (p.deck_w / 2 + SV_T / 2 + 0.004) + sgn * p.arm_shoulder_y_extra
        # elbow servo box: CAD places it centred on the ARM PLANE and hanging
        # below the elbow axis; the round-2 placeholder put it inboard+centred.
        _el_y = 0.0 if p.arm_cad_servos else -sgn * SV_T / 2
        _el_z = -(SV_LEN / 2 - SV_AXIS_OUT) if p.arm_cad_servos else 0.0
        _el_box = f'size="{_f(SV_WID/2)} {_f(SV_T/2)} {_f(SV_LEN/2)}" mass="{p.m_neck_servo}"'
        assert not p.arm_elbow_servo_upper or p.arm_cad_servos, "arm_elbow_servo_upper needs arm_cad_servos"
        # the elbow servo's box: on the forearm, or (arm_elbow_servo_upper) on
        # the upper arm, case running up from the elbow axis
        _fore_servo = "" if p.arm_elbow_servo_upper else \
            f'<geom class="servo" type="box" pos="0 {_f(_el_y)} {_f(_el_z)}" {_el_box}/>'
        _upper_servo = "" if not (p.arm_elbow and p.arm_elbow_servo_upper) else \
            f'<geom class="servo" type="box" pos="0 0 {_f(-p.arm_len + (SV_LEN / 2 - SV_AXIS_OUT))}" {_el_box}/>'
        hand = f'<geom {_fc(p)}type="sphere" pos="0 0 {_f(-p.arm_len)}" size="0.012" mass="0.005" friction="1.0 0.02 0.001" rgba="0.2 0.2 0.2 1"/>'
        if p.arm_elbow:
            _el_eul = f' euler="0 {p.arm_elbow_hold:g} 0"' if p.arm_elbow_hold else ""
            _el_ref = f' ref="{p.arm_elbow_hold:g}"' if p.arm_elbow_hold else ""
            hand = f"""<body name="{side}_forearm" pos="0 0 {_f(-p.arm_len)}"{_el_eul}>
          <joint name="{side}_elbow" axis="0 1 0" range="{p.elbow_phys[0]:.0f} {p.elbow_phys[1]:.0f}"{_el_ref}/>
          {_fore_servo}
          <geom {_fc(p)}type="capsule" fromto="0 0 0 0 0 {_f(-p.arm_fore_len)}" size="0.006" mass="{p.arm_mass*0.6 if p.arm_fore_mass is None else p.arm_fore_mass}" rgba="0.82 0.84 0.87 1"/>
          <geom {_fc(p)}type="sphere" pos="0 0 {_f(-p.arm_fore_len)}" size="0.012" mass="0.005" friction="1.0 0.02 0.001" rgba="0.2 0.2 0.2 1"/>
        </body>"""
        _sh_servo = "" if p.arm_girdle else f'<geom class="servo" type="box" pos="0 {_f(-sgn*SV_T/2)} 0" size="{_f(SV_WID/2)} {_f(SV_T/2)} {_f(SV_LEN/2)}" mass="{p.m_neck_servo}"/>'
        if p.arm_girdle:
            # the stator lives in the girdle: a TORSO geom, lying fore-aft with
            # the cable end aft (case x axis-35.11..axis+10.11), its mid-plane
            # 22.95 mm inboard of the arm plane (dimensions_v6 ARM_SERVO_MID_Y)
            _cx = p.arm_shoulder_x - (SV_LEN / 2 - SV_AXIS_OUT)
            _cy = sgn * (abs(y) - 0.02295)
            out.append(f'\n      <geom class="servo" type="box" pos="{_f(_cx)} {_f(_cy)} {_f(zs)}" size="{_f(SV_LEN/2)} {_f(SV_T/2)} {_f(SV_WID/2)}" mass="{p.m_neck_servo}"/>')
        _ref = f' ref="{p.arm_hold:g}"' if p.arm_hold else ""
        arm_inner = f"""<joint name="{side}_shoulder" axis="0 1 0" range="{p.shoulder_phys[0]:.0f} {p.shoulder_phys[1]:.0f}"{_ref}/>   <!-- 0 = hanging down, 90 = straight back, 180 = up along the torso, 270 = straight forward -->
        {_sh_servo}{_upper_servo}
        <geom {_fc(p)}type="capsule" fromto="0 0 0 0 0 {_f(-p.arm_len)}" size="0.006" mass="{p.arm_mass}" rgba="0.82 0.84 0.87 1"/>
        {hand}"""
        if p.arm_abd:
            # a proximal ab/adduction joint, axis X like hip_roll: same sign
            # convention (+ = away from the centreline on the LEFT side).
            abd_lo, abd_hi = ((-p.arm_abd_add, p.arm_abd_abd) if side == "L"
                              else (-p.arm_abd_abd, p.arm_abd_add))
            out.append(f"""
      <body name="{side}_shoulder_abd" pos="{_f(p.arm_shoulder_x)} {_f(y)} {_f(zs)}">
        <joint name="{side}_abd" axis="1 0 0" range="{abd_lo:.0f} {abd_hi:.0f}"/>   <!-- 0 = arm hangs at the torso side, + = swings OUT to the side -->
        <geom class="servo" type="box" pos="{_f(-sgn*0.004)} 0 0" size="{_f(SV_T/2)} {_f(SV_WID/2)} {_f(SV_LEN/2)}" mass="{p.m_neck_servo}"/>
        <body name="{side}_arm" pos="0 0 0">
          {arm_inner}
        </body>
      </body>""")
        else:
            _eul = f' euler="0 {p.arm_hold:g} 0"' if p.arm_hold else ""
            out.append(f"""
      <body name="{side}_arm" pos="{_f(p.arm_shoulder_x)} {_f(y)} {_f(zs)}"{_eul}>
        {arm_inner}
      </body>""")
    return "".join(out)


def _tail(p: DesignParams) -> str:
    """one STS3215, axis Y, case at the root on the housing rear; the rod points
    straight back at 0 deg (-x), positive lifts the tip (-90 = straight down)."""
    if not p.tail:
        return ""
    tx = -p.tail_len * math.cos(math.radians(p.tail_rest))
    tz = p.tail_len * math.sin(math.radians(p.tail_rest))
    return f"""
      <body name="tail" pos="{_f(p.tail_x)} 0 {_f(p.tail_z)}">
        <joint name="tail_pitch" axis="0 1 0" range="-150 120"/>
        <!-- case on the -y side of the horn plane, long axis forward under the housing (rear face 10 mm
             behind the axis); the rod runs on the +y side of the horn so it clears the case at EVERY angle -->
        <geom class="servo" type="box" pos="{_f(SV_LEN/2 - SV_AX_OUT)} {_f(-SV_T/2 + 0.003)} 0" size="{_f(SV_LEN/2)} {_f(SV_T/2)} {_f(SV_WID/2)}" mass="{p.m_neck_servo}"/>
        <geom {_fc(p)}type="capsule" fromto="0 0.009 0 {_f(tx)} 0.009 {_f(tz)}" size="0.006" mass="{p.tail_mass}" rgba="0.82 0.84 0.87 1"/>
        <geom {_fc(p)}type="sphere" pos="{_f(tx)} 0.009 {_f(tz)}" size="0.014" mass="0.010" friction="1.0 0.02 0.001" rgba="0.2 0.2 0.2 1"/>
      </body>"""


def _skid(p: DesignParams) -> str:
    """seat skid: a rounded shell on the pelvis underside, its sole at
    skid_bot above the yaw axis. The body sits on it (fall_collision class)
    when the hips are folded; convex (a capsule end) so it rolls the torso
    forward as the shanks extend, instead of catching an edge."""
    if not p.skid:
        return ""
    # capsule from fore to aft along the pelvis bottom
    x0 = p.skid_x - p.skid_len / 2
    x1 = p.skid_x + p.skid_len / 2
    return f"""
      <body name="skid" pos="0 0 {_f(p.skid_bot)}">
        <geom name="skid_shell" {_fc(p)}type="capsule" fromto="{_f(x0)} 0 0 {_f(x1)} 0 0" size="{_f(p.skid_w/2)}"
              mass="{p.skid_mass}" friction="1.0 0.02 0.001" rgba="0.20 0.22 0.25 1"/>
      </body>"""


def _head(p: DesignParams) -> str:
    if not p.torso_v7 or p.bird_body or not p.head:   # bird_body: the slab IS the head, no neck servo/joint
        return ""
    zn = p.deck_bot + p.deck_t
    head_body = f"""
      <body name="head" pos="0 0 {_f(zn + SV_T + 0.004)}">
        <joint name="neck_yaw" axis="0 0 1" range="-90 90"/>
        <geom name="head_shell" {_fc(p)}type="box" pos="0.005 0 {_f(p.head_h/2)}" size="0.028 0.030 {_f(p.head_h/2)}" mass="{p.m_head}" rgba="0.82 0.84 0.87 1" group="1"/>
        <geom type="box" pos="0.036 0 {_f(p.head_h*0.6)}" size="0.005 0.012 0.012" mass="0.003" rgba="0.1 0.1 0.1 1" group="1"/>
        <site name="camera" pos="0.041 0 {_f(p.head_h*0.6)}" size="0.003" rgba="0 1 0 0.6"/>
      </body>"""
    tx, tz, pitch, identity = _torso_transform(p)
    if identity:
        return head_body
    # head_block: the SAME transform as torso_block (a separate body, not a
    # nested one, so the neck_yaw joint's qpos slot stays right after the 12
    # leg joints -- see the long comment in _torso()'s non-identity branch).
    return f"""
      <body name="head_block" pos="{_f(tx)} 0 {_f(tz)}" euler="0 {pitch:.6g} 0">{head_body}
      </body>"""


def build_xml(p: DesignParams) -> str:
    z0 = p.z_yaw_above_sole - p.hip_z  # torso origin above the floor: the yaw
                                       # axis itself (torso origin + hip_z)
                                       # still sits at leg-reach height
    d = p.deck_x
    deck_cx = (d[0] + d[1]) / 2
    deck_hx = (d[1] - d[0]) / 2
    zdeck = p.housing_h + p.deck_t / 2
    r = math.radians
    acts = []
    for side in ("L", "R"):
        roll_rng = ((-p.hip_roll_add, p.hip_roll_abd) if side == "L"
                    else (-p.hip_roll_abd, p.hip_roll_add))
        kr = p.knee_range
        hp = p.hip_pitch_range
        ank_ctrl = p.ankle_range if p.ankle_ctrl is None else p.ankle_ctrl
        for jn, lo, hi in (
            ("hip_yaw", -p.yaw_range, p.yaw_range),
            ("hip_roll", roll_rng[0], roll_rng[1]),
            ("hip_pitch", hp[0], hp[1]),
            ("knee", kr[0], kr[1]),
            ("ankle", -ank_ctrl, ank_ctrl),
            ("ankle_roll", -p.ankle_roll_range, p.ankle_roll_range),
        ):
            acts.append(f'    <position name="{side}_{jn}" joint="{side}_{jn}" '
                        f'ctrlrange="{r(lo):.10f} {r(hi):.10f}"/>  <!-- {lo:.0f} .. {hi:.0f} -->')
    if p.torso_v7 and not p.bird_body and p.head:
        acts.append(f'    <position name="neck_yaw" joint="neck_yaw" ctrlrange="{r(-90):.10f} {r(90):.10f}"/>  <!-- head yaw -->')
    if p.arms:   # actuator order == joint (qpos) order: per arm [abd,] shoulder[, elbow], then the tail
        for side in ("L", "R"):
            if p.arm_abd:
                abd_lo, abd_hi = ((-p.arm_abd_add, p.arm_abd_abd) if side == "L"
                                  else (-p.arm_abd_abd, p.arm_abd_add))
                acts.append(f'    <position name="{side}_abd" joint="{side}_abd" ctrlrange="{r(abd_lo):.10f} {r(abd_hi):.10f}"/>')
            acts.append(f'    <position name="{side}_shoulder" joint="{side}_shoulder" ctrlrange="{r(p.shoulder_phys[0]):.10f} {r(p.shoulder_phys[1]):.10f}"/>')
            if p.arm_elbow:
                acts.append(f'    <position name="{side}_elbow" joint="{side}_elbow" ctrlrange="{r(p.elbow_phys[0]):.10f} {r(p.elbow_phys[1]):.10f}"/>')
    if p.tail:
        acts.append(f'    <position name="tail_pitch" joint="tail_pitch" ctrlrange="{r(-150):.10f} {r(120):.10f}"/>')
    acts_s = "\n".join(acts)
    pairs = []
    if not p.self_collide:
        # opt-IN collision: only what is listed here can ever touch. The col_*
        # proxies are deliberately coarse (col_foot is a 20 mm slab of the full
        # footprint), which is fine as a conservative toe-overlap check for the
        # walk but is not the part.
        segs = ("col_thigh", "col_shank", "col_ankle", "col_foot")
        for a in segs:
            for b in segs:
                pairs.append(f'    <pair geom1="L_{a}" geom2="R_{b}"/>')
        pairs.append('    <pair geom1="L_sole" geom2="R_sole"/>')
    # with self_collide the real geoms collide directly (see the class
    # definitions below), so no pair list is needed -- and none can be
    # forgotten.
    pairs_s = "\n".join(pairs)
    yaw_case = (SV_LEN / 2, SV_WID / 2, SV_T / 2)
    return f"""<mujoco model="bimo_biped_v6ar">
  <!-- GENERATED by sim/gen_plant_v6.py -- edit the generator, not this file.
       v6 body: 6 DOF/leg with ANKLE ROLL, {p.summary()}.
       See sim/gen_plant_v6.py for the mass model and docs/design-v6/2026-09-13-design-record.md
       for the design record. -->
  <compiler angle="degree" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>

  <visual>
    <global offwidth="900" offheight="1100"/>
    <headlight diffuse="0.7 0.7 0.7" ambient="0.35 0.35 0.35"/>
  </visual>

  <default>
    <joint type="hinge" damping="0.6" armature="0.008" frictionloss="0.02" limited="true"/>
    <position kp="40" forcerange="-3 3"/>
    <geom contype="0" conaffinity="0"/>
    <default class="servo">
      <geom type="box" contype="2" conaffinity="{_selfaff(p)}" group="1" rgba="0.22 0.23 0.27 1"/>
    </default>
    <default class="pad">
      <geom type="sphere" size="0.003" contype="1" conaffinity="0" mass="0"
            friction="{_pad_friction(p)}" condim="4"{_pad_priority(p)} rgba="0.20 0.21 0.24 1"/>
    </default>
    <default class="fallcol">
      <geom contype="2" conaffinity="{_selfaff(p)}" group="1" friction="0.8 0.02 0.001" condim="4"/>
    </default>
    <default class="legcol">
      <geom type="capsule" size="0.0147" contype="0" conaffinity="0" mass="0"
            group="4" rgba="0.85 0.35 0.25 0.30"/>
    </default>
  </default>

  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.87 0.89 0.92"
             rgb2="0.77 0.80 0.85" width="512" height="512"/>
    <material name="floor_mat" texture="grid" texrepeat="24 24" texuniform="true"/>
  </asset>

  <worldbody>
    <light pos="0.6 0.4 1.5" dir="-0.4 -0.3 -1" directional="true"/>
    <geom name="floor" type="plane" size="3 3 0.1" contype="1" conaffinity="3"
          material="floor_mat" friction="1 0.02 0.001" condim="4"/>

    <!-- torso origin = hip yaw axis height, on the centreline -->
      <body name="torso" pos="0 0 {_f(z0)}">
      <freejoint/>
{_torso(p)}
{_leg(p, "L")}
{_leg(p, "R")}{_head(p)}{_arms(p)}{_tail(p)}{_skid(p)}
    </body>
  </worldbody>

  <actuator>
{acts_s}
  </actuator>

  <contact>
{pairs_s}
  </contact>

  <sensor>
    <framezaxis objtype="site" objname="imu" name="torso_up"/>
    <framepos   objtype="site" objname="imu" name="torso_pos"/>
  </sensor>
</mujoco>
"""


def params_from_args(argv=None) -> tuple[DesignParams, argparse.Namespace]:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--out", default=None,
                    help=f"default: build/v6/sim/{OUT_NAME}")
    ap.add_argument("--knee", choices=("fwd", "bwd"), default=None)
    ap.add_argument("--torso-v7", action="store_true", help="Pi 4B torso + neck servo + head")
    ap.add_argument("--servo", choices=("sts3215", "sts3250"), default=None,
                    help="servo mass everywhere (case is identical)")
    ap.add_argument("--set", nargs="*", default=[], metavar="KEY=VAL",
                    help="override any DesignParams field")
    ap.add_argument("--measured-stops", action="store_true",
                    help="the joint stops measured on the robot 2026-11-02 (measured_stops), "
                         "policy ranges unchanged")
    a = ap.parse_args(argv)
    p = measured_stops() if a.measured_stops else DesignParams()
    if a.knee:
        p.knee = a.knee
    if a.torso_v7:
        p.torso_v7 = True
    if a.servo == "sts3250":
        p.servo_mass = 0.0745
    for kv in a.set:
        k, v = kv.split("=", 1)
        cur = getattr(p, k)
        if isinstance(cur, bool):
            setattr(p, k, v.lower() in ("1", "true", "yes"))
        elif isinstance(cur, tuple):
            setattr(p, k, tuple(float(x) for x in v.split(",")))
        elif isinstance(cur, str):
            setattr(p, k, v)
        else:
            setattr(p, k, type(cur)(v))
    return p, a


def main(argv=None):
    p, a = params_from_args(argv)
    if a.out is None:
        # imported here, not at the top: dozens of sim scripts import this module
        sys.path.insert(0, os.path.dirname(HERE))
        from paths import build_dir
        a.out = os.path.join(build_dir("v6", "sim"), OUT_NAME)
    xml = build_xml(p)
    with open(a.out, "w") as f:
        f.write(xml)
    import mujoco
    m = mujoco.MjModel.from_xml_path(a.out)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    print(f"wrote {a.out}")
    print(f"  {p.summary()}")
    print(f"  nq {m.nq} nv {m.nv} nu {m.nu}  total mass {m.body_subtreemass[0]:.3f} kg  "
          f"CoM z {d.subtree_com[0][2]:.3f} m")
    # lowest pad
    zmin = min(d.geom_xpos[g][2] - m.geom_size[g][0] for g in range(m.ngeom)
               if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").find("_pad_") > 0)
    print(f"  lowest pad z {zmin:+.4f} (should be ~0)")


if __name__ == "__main__":
    main()
