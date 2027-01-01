"""Fly-in assembly animation for the v6 robot (the memory rule: on every CAD
layout change, animate the parts flying in along their real insertion paths
to prove they fit).

Each piece of assembly_v6.robot() gets an INSERTION vector -- the direction it
is offered in on the bench, from the part modules' SERVO_INSERT specs where
they exist (servos into grip channels along +z from below, the roll servo
down into the foot cradle, the yaw servos up into their cells, the Pi stack
in from the front, power lite and the pack in from the rear, the head down onto
the neck horn) -- and flies in from 60 mm out along that vector over its own
time slot, one group at a time: the torso in docs/assembly.md section 7's
order, with each leg built up under it. Frames are rendered with MuJoCo
from the pieces' STLs into build/v6/movies: the .mp4 and a two-row filmstrip
png beside it.

    .venv/bin/python cad/v6/animate_v6.py            # build/v6/movies/assembly_v6_flyin_arms.mp4 + _strip.png (the robot)
    ARMS=0 .venv/bin/python cad/v6/animate_v6.py     # ..._flyin.mp4 + _strip.png (armless)

The filmstrip is two rows: the whole build at even intervals, then the parts
this build is ABOUT caught halfway along their insertion paths (FEATURE_GROUPS:
the bearing housing going up, the Pi stack, power lite on its carrier, the pack
and the rear door, then the upper arms; armless, the yaw servos first). Rear
insertions are seen from behind.
"""
from __future__ import annotations

import os
import sys
import tempfile

os.environ.setdefault("MUJOCO_GL", "cgl" if sys.platform == "darwin" else "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", ".."))

import numpy as np  # noqa: E402
from build123d import export_stl  # noqa: E402
import assembly_v6 as A  # noqa: E402
import dimensions_v6 as V  # noqa: E402
from paths import build_dir  # noqa: E402

# label prefix -> (insertion direction in the world, the group order)
# direction = where the part COMES FROM (unit vector), applied as an offset
INSERT = [
    # The torso first, in the order of docs/assembly.md section 7's table
    # (torso_screws_v9.ORDER, which CAD checks a driver can reach); +x is forward.
    ("pelvis_v9",          (0, 0, 1), 0),    # the pelvis, upright on the stand
    ("frame_v9",           (0, 0, 1), 1),    # step 1 (7a): the frame down onto it
    ("servo_hip_yaw_",     (0, 0, -1), 2),   # step 2 (7b): yaw servos UP into their cells
    ("tray_v9",            (-1, 0, 0), 3),   # step 3 (7c): the battery tray onto the aft wall
    ("yaw_bearing_housing", (0, 0, -1), 4),  # step 4 (7e): the housing UP under the cells, both
    ("bearing_outer_",     (0, 0, -1), 4),   # bearings already pressed into it (7d, so the inner
    ("bearing_inner_",     (0, 0, -1), 4),   # races come with it)
    ("yaw_carrier_",       (0, 0, -1), 5),   # 7f: each carrier UP through its bearing onto the horn
    ("servo_hip_roll_",    (0, 0, -1), 6),   # 7g: the roll servo UP into the carrier's bay
    # Each leg (sections 3-6, 8), built up in place under its roll servo.
    ("foot_",              (0, 0, -1), 7),   # the foot
    ("sole_",              (0, 0, -1), 7),   # silicone sole stuck on from below
    ("servo_ankle_roll_",  (0, 0, 1), 8),    # roll servo dropped into the cradle
    ("ankle_link_",        (0, 0, 1), 9),    # link lowered onto the roll servo discs
    ("servo_ankle_pitch_", (0, 0, 1), 10),   # already in its grip channel (entered along +z from below on
                                              # the bench); shown arriving with the link above it
    ("shin_",              (0, 0, 1), 11),
    ("servo_knee_",        (0, 0, 1), 11),
    ("thigh_",             (0, 0, 1), 12),
    ("servo_hip_pitch_",   (0, 0, 1), 12),
    ("hip_yoke_",          (0, 0, 1), 13),   # the yoke onto the pitch servo discs, round the roll servo
    ("gd_mock",            (1, 0, 0), 14),   # step 5 (9a): the Pi, then the General Driver, from the front
    ("stack_standoffs_mock", (1, 0, 0), 14),
    ("pi4_mock",           (1, 0, 0), 14),
    ("front_cover_v9",     (1, 0, 0), 15),   # step 6 (9a): the front cover
    ("bms_carrier_v9",     (-1, 0, 0), 16),  # steps 7 and 8 (9b): the protection board in its holder on
    ("bms_holder_v9",      (-1, 0, 0), 16),  # the carrier (step 7, on the bench: shown as one unit), then
    ("bms_mock",           (-1, 0, 0), 16),  # that and power lite into the back bay from the rear
    ("power_board_mock",   (-1, 0, 0), 16),
    ("switch_panel_v9",    (0, 0, 1), 17),   # step 9 (9c): the switch panel, its switches in it
    ("switches_mock",      (0, 0, 1), 17),
    ("roof_v9",            (0, 0, 1), 18),   # step 10 (9c): the deck
    ("sd_door_v9",         (0, -1, 0), 19),  # step 11 (9c): the side doors, from the sides
    ("usb_door_v9",        (0, 1, 0), 19),
    ("pack_mock",          (-1, 0, 0), 20),  # step 12 (10): the pack on edge, in from the rear,
    ("rear_door_v9",       (-1, 0, 0), 21),  # then the rear door and its thumbscrew
    ("door_screw_mock",    (-1, 0, 0), 21),
    # Step 13 (11b): the girdle onto the deck.
    # The neck is built into its tube ON THE BENCH (neck_floor.py): the floor
    # screwed up into the tube's bosses, the servo dropped in onto it and
    # screwed from below. Then the girdle (or, armless, the collar) goes onto
    # the deck with the floor passing down through the battery aperture. The
    # film shows the tube + floor going down together, then the servo going
    # into the tube from above -- on the bench the servo is in before the
    # tube goes on (its stator screws are under the floor, over the pack).
    ("shoulder_girdle_v6", (0, 0, 1), 22),
    ("neck_collar",        (0, 0, 1), 22),
    ("neck_floor",         (0, 0, 1), 22),
    ("servo_neck",         (0, 0, 1), 23),   # dropped into the tube from above, onto the floor's pads
    ("head",               (0, 0, 1), 24),
    # ARMS (cad/v6/arm_v6.py): each shoulder servo pushed into its pod along
    # its own axis from OUTBOARD, cheek off (the features on both its faces
    # stand proud along the axis, so that is the only way in), then the cheek
    # on along the same axis and screwed from outboard (shoulder_girdle_v6.
    # INSERT) -> upper arm offered straight IN onto the horn along the joint
    # axis, the one direction a single-sided horn plate can arrive from ->
    # elbow servo slid into the upper arm's grip channel from the FRONT (the
    # same channel entry leg_link uses) -> forearm lifted UP, its fork tines
    # either side of the two discs.
    ("servo_shoulder_",    (0, 1, 0), 25),
    ("shoulder_cheek_",    (0, 1, 0), 25),
    ("arm_upper_",         (0, 1, 0), 26),
    ("arm_head_insert_",   (0, 1, 0), 26),   # glued into the upper arm's head on the bench: arrives with it
    ("servo_elbow_",       (1, 0, 0), 27),
    ("arm_fore_",          (0, 0, -1), 28),
]
# filmstrip row 2, by arms?: the insertion groups the strip shows -- the torso's
# (bearing housing, Pi stack, power lite and its carrier, pack, rear door), then
# the upper arms, or armless the yaw servos first
FEATURE_GROUPS = {True: (4, 14, 16, 20, 21, 26), False: (2, 4, 14, 16, 20, 21)}
FLY_MM = 60.0
FRAMES_PER_GROUP = 14
HOLD = 6


def plan(comp):
    out = []
    for i, ch in enumerate(comp.children):
        for pref, d, grp in INSERT:
            if ch.label.startswith(pref):
                v = np.array(d, float)
                # a LATERAL insertion is handed: the left arm is offered from
                # +y, the right from -y. Anything that flies in along y and
                # belongs to a side gets its vector mirrored with the part.
                if v[1] and ch.label.endswith("_R"):
                    v = v * np.array([1.0, -1.0, 1.0])
                out.append((i, ch, v, grp))
                break
        else:
            out.append((i, ch, np.array([0, 0, 1.0]), 99))
    return out


def main():
    import mujoco
    import imageio
    comp = A.robot({})
    pieces = plan(comp)
    tmp = tempfile.mkdtemp(prefix="v6fly_")
    for i, ch, d, grp in pieces:
        export_stl(ch, os.path.join(tmp, f"p{i}.stl"))
    ngroups = max(g for _, _, _, g in pieces if g < 99) + 1
    # one MJCF with every piece as a free-positioned body (mocap) so we can move it per frame
    # extent 4 / shadowsize 8192: the shadow frustum is sized from the model extent,
    # and at the part-sized default the 4 m floor lies far outside it -- llvmpipe
    # (Mesa software EGL) then speckles the floor's horizon with shadow acne (#80).
    xml = ['<mujoco><compiler meshdir="."/><statistic extent="4"/><visual><global offwidth="1280" offheight="960"/><headlight diffuse="0.55 0.55 0.55" ambient="0.35 0.35 0.37"/><quality shadowsize="8192"/></visual>',
           '<asset><texture name="sky" type="skybox" builtin="gradient" rgb1="0.95 0.96 0.97" rgb2="0.84 0.86 0.90" width="256" height="256"/>',
           '<texture name="grid" type="2d" builtin="checker" rgb1="0.9 0.9 0.92" rgb2="0.8 0.8 0.84" width="512" height="512"/>',
           '<material name="floor" texture="grid" texrepeat="10 10" texuniform="true"/>']
    xml += [f'<mesh name="p{i}" file="p{i}.stl" scale="0.001 0.001 0.001"/>' for i, *_ in pieces]
    xml += ['</asset><worldbody><light pos="0.5 0.5 1.5" dir="-0.3 -0.3 -1" directional="true"/>',
            '<geom type="plane" size="2 2 0.1" material="floor"/>']
    for i, ch, d, grp in pieces:
        c = tuple(ch.color) if ch.color else (0.8, 0.8, 0.8, 1)
        xml.append(f'<body name="b{i}" mocap="true"><geom type="mesh" mesh="p{i}" rgba="{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 1"/></body>')
    xml += ['</worldbody></mujoco>']
    with open(os.path.join(tmp, "fly.xml"), "w") as f:
        f.write("\n".join(xml))
    m = mujoco.MjModel.from_xml_path(os.path.join(tmp, "fly.xml"))
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, 960, 1280)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0, V.TOP_Z / 2000.0]
    # 1.5 is the framing every committed default filmstrip was shot at -- left
    # alone so this change does not silently re-shoot them. The arms make the
    # robot 223 mm wide and add five groups, so their own film pulls in.
    cam.distance = 1.15 if A.arms_on() else 1.5
    cam.elevation = -12
    frames = []
    total = ngroups * (FRAMES_PER_GROUP + HOLD)

    def pose_frame(f):
        grp_f = f // (FRAMES_PER_GROUP + HOLD)
        sub = f % (FRAMES_PER_GROUP + HOLD)
        for k, (i, ch, dvec, grp) in enumerate(pieces):
            if grp < grp_f:
                s = 1.0
            elif grp == grp_f:
                s = min(1.0, sub / FRAMES_PER_GROUP)
                s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            else:
                s = 0.0
            off = dvec * FLY_MM * (1.0 - s) / 1000.0
            d.mocap_pos[k] = off if s > 0.0 or grp == grp_f else off + np.array([0, 0, 5.0])  # not-yet parts parked out of view
        mujoco.mj_forward(m, d)

    for f in range(total + 20):
        pose_frame(f)
        cam.azimuth = 140 + 40 * f / (total + 20)
        r.update_scene(d, cam)
        frames.append(r.render().copy())
    suffix = ""
    if A.ankle_link_variant() != "box":
        suffix += "_ankle_" + A.ankle_link_variant()
    if A.arms_on():
        suffix += "_arms"
    out = os.path.join(build_dir("v6", "movies"), f"assembly_v6_flyin{suffix}.mp4")
    with imageio.get_writer(out, fps=20, codec="libx264", quality=8, macro_block_size=None) as w:
        for fr in frames:
            w.append_data(fr)
    # Row 1 = the whole build at even intervals; row 2 = the groups this
    # build is ABOUT, each caught halfway along its insertion path (uniform
    # samples of 19 groups land mostly on the legs and miss the thing the
    # film was made to prove).
    present = {g for _, _, _, g in pieces}
    feature = [g for g in FEATURE_GROUPS[A.arms_on()] if g in present]
    n = len(feature)
    per = FRAMES_PER_GROUP + HOLD
    top = np.linspace(0, len(frames) - 1, n).astype(int)
    # row 2: each feature group halfway in, the camera closed in on that
    # group's own parts (at their seats) so the insertion is legible
    close = []
    for g in feature:
        pose_frame(g * per + FRAMES_PER_GROUP // 2)
        lo, hi = np.full(3, 1e9), np.full(3, -1e9)
        for _, ch, dvec, grp in pieces:
            if grp == g:
                bb = ch.bounding_box()
                a, b = np.array([bb.min.X, bb.min.Y, bb.min.Z]) / 1e3, np.array([bb.max.X, bb.max.Y, bb.max.Z]) / 1e3
                lo = np.minimum(lo, np.minimum(a, a + dvec * FLY_MM / 2e3))
                hi = np.maximum(hi, np.maximum(b, b + dvec * FLY_MM / 2e3))
        cam.lookat[:] = (lo + hi) / 2
        cam.distance = max(0.22, 2.2 * float(np.linalg.norm(hi - lo)))
        # a part that comes in from the rear is seen from behind
        rear = any(dvec[0] < 0 for _, _, dvec, grp in pieces if grp == g)
        cam.azimuth, cam.elevation = (40 if rear else 150), -20
        r.update_scene(d, cam)
        close.append(r.render().copy())
    rows = [np.concatenate([frames[i][::2, ::2] for i in top], axis=1),
            np.concatenate([fr[::2, ::2] for fr in close], axis=1)]
    imageio.imwrite(os.path.splitext(out)[0] + "_strip.png", np.concatenate(rows, axis=0))
    print("wrote", out, "and the filmstrip;", len(frames), "frames,", len(pieces), "pieces in", ngroups, "groups")


if __name__ == "__main__":
    main()
