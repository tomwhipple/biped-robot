"""Issue #417 study tool: why the arm-assisted get-up stands on the v8 plant and
not on the v9 torso, and where a new one could pass the weight from hands to feet.

v9 raises the shoulders 50.6 mm (arm body z 0.09016 -> 0.14076 in the torso
frame); the arms are unchanged (160 + 160 mm, a 12 mm hand sphere at the
forearm tip). Hypothesis: pure reach -- the hands no longer touch the floor
when the CoM gets over the feet. Subcommands:

  variant   write a hybrid plant by text-editing a built one (study_<tag>.xml
            next to the base, so its relative meshdir still resolves):
              --shoulder-dz MM  the shoulders (arm bodies, the two shoulder
                                servo boxes just before them, the `girdle`
                                collision box and the torso's shoulder visual
                                meshes: girdle, cheeks, shoulder servos) up/down.
                                Head, neck and the torso inertial do not move.
              --fore-dl MM      a longer forearm: the hand sphere moves out by dl
                                and the forearm fallcol box stretches by dl.
              --upper-dl MM     a longer upper arm: the forearm body, the elbow
                                servo box and elbow servo mesh move out by dl,
                                the upper-arm fallcol box stretches by dl.
              --range J=lo,hi   a joint's mechanical stop (jnt_range, deg) AND its
                                actuator ctrlrange (rad) -- the env's command clip
                                (walker_env.policy_range) is the ctrlrange.
                                Roles (knee, shoulder, ...) set both sides; the
                                roll/yaw roles are mirrored (R gets -hi,-lo).
            APPROXIMATION: the explicit <inertial> of the arm bodies is left as
            built, so fore-dl / upper-dl move the contact geometry and reach but
            not the mass distribution (the hand sphere is 5 g, the boxes 12-20 g;
            MuJoCo ignores geom masses on a body with an <inertial> anyway).
            The upper-arm CAD mesh is not stretched (visual only).

  handover  static map of symmetric sagittal poses with both soles flat on the
            floor: the whole-body CoM over the soles AND a hand on the floor --
            where weight can pass from hands+feet to feet quasi-statically.
            The robot is placed with the soles levelled (A._levelled_pose's
            rotation about y) and their bottoms at z = 0, so everything is in
            world coordinates with x measured from the mean sole centre.
            Arm kinematics over the arm grid is vectorised (checked against
            mj_kinematics at start-up); leg gravity torques follow
            A._levelled_pose (checked against it at start-up).
            Floor penetration: analytic lowest point of every primitive
            collision geom (box/sphere/capsule) -- exact for those shapes.
            A non-sole, non-hand part may not sink > 3 mm; for the arm, a part
            may sink at most 3 mm deeper than the hand (a hand "below the floor"
            stands for a nearby arm angle that puts it on the floor).
            Self-penetration: see SELF-COLLISION below.
            --fix ROLE=deg (hip_roll, hip_yaw, ankle_roll) holds a mirrored
            non-sagittal offset (L = +deg, R = -deg: hip_roll + on L = abduction)
            and keeps only poses whose two soles stay flat within 3 deg.
            --range ROLE=lo,hi widens the grid past the plant's joint ranges;
            every candidate then lists the joints beyond the XML range.

  pose      vet ONE arbitrary pose (any joints, beyond the XML ranges allowed):
            joints out of range, self-penetrating pairs of the collision proxies
            and, separately, of the CAD visual meshes (convex hulls), floor
            penetrations, CoM vs the soles, hand heights.

  run       roll out a keyframe sequence (A.run) with a rich per-key trace, or
            over A.SEARCH_CONDS / A.grid_conds() in a fork pool. The trace's
            com / hand / pitch are in the world frame along a fixed horizontal
            axis (see Tracer); --show J,... prints commanded target, the goal
            actually sent (after the clip and tick quantiser) and the joint
            angle; --stall-report adds per-key top-3 |torque|/stall joints.
            --film OUT.png [--film-n 16] [--film-view side|front34] renders
            the nominal rollout to one contact sheet (render_film) on the CPU:
            Mesa llvmpipe through EGL (docs/assembly.md's recipe, set at the
            top of this file), never the GPU. --keys takes a bare key list or
            an object with a "keys" list (the search output).

SELF-COLLISION. The built plant tests almost no self-contact: geoms default to
contype 0 / conaffinity 0; class servo and fallcol have contype 2 / conaffinity
0, the floor contype 1 / conaffinity 3, so the physics only collides the floor
with the servo/fallcol boxes, the hand spheres and the sole pads; the explicit
<pair>s add left-leg vs right-leg capsules/boxes (thigh, shank, ankle, foot) and
sole vs sole. Arm vs torso, thigh vs torso, forearm vs thigh, foot vs seat are
NOT collided in a rollout (parts pass through each other). This tool therefore
checks its own pairs: every two "proxy" geoms on different rigid links, where a
proxy is a primitive geom that collides with anything (contype/conaffinity or
in a <pair>) or a group-3 structural primitive (e.g. the hip yoke, yaw carrier,
battery). Pairs on non-adjacent links count the penetration beyond what the
pair already has in the all-zeros pose (design overlap); pairs on parent/child
links (whose proxies overlap at the joint by design) count only the penetration
beyond the same pose with the connecting joint clamped into its XML range --
i.e. nothing while the joint is inside its stop. mj_geomDistance gives the
signed distance (box-box, box-capsule, ... are exact convex queries). The CAD
check in `pose` runs mj_geomDistance on the visual meshes, which MuJoCo
collides as CONVEX HULLS: brackets and U-shaped parts are filled in, so it
over-reports (adjacent links always overlap); it is a screen for a real CAD
interference check, not a substitute.

COMMAND CLIP (for --range variants): A.run maps a target through
A._inv -> clip to env._lo/_hi -> env._action_to_ctrl. env._lo/_hi =
walker_env.policy_range(model) = the actuator ctrlrange where the actuator is
ctrllimited (else jnt_range). Then quantize_ticks clamps every target to the
encoder's 0..4095 ticks = -180 .. +179.9 deg (so shoulder 200 is unreachable in
the env even though the built ctrlrange allows it), and MuJoCo enforces
jnt_range as the hard stop (limited="true"). `variant --range` rewrites both
jnt_range and ctrlrange; `variant --tick-center J=deg` records (sidecar
study_TAG.json) a re-zeroed horn, and `run` then sets that servo's entry of the
env instance's tick-centre arrays (_tick_ctr, _tick_ctr_p), which the single
angle<->tick conversion _quant_angle uses for the goal ticks in step() and the
joint readback in _obs(), so that servo's window is deg +-180 (see
apply_tick_center; the env already centres the shoulders on
walker_env._TICK_CENTER_DEG, so a sidecar asking for the same centre changes
nothing). MuJoCo accepts a hinge range wider than 360 deg (qpos is
unwrapped); `variant` warns past 355 deg because a single-turn servo cannot serve
it.

OFFSET KEYS: G.q_from_offsets gives a role key (e.g. hip_roll) the SAME value on
both sides, which for roll/yaw is NOT a mirrored pose. This tool mirrors the
roll/yaw roles (hip_roll, hip_yaw, ankle_roll: R = -L) in `--keys` files,
`pose --set`, `handover --fix`; named sequences (--seq) pass through untouched.

    PY="env CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl /home/claw/code/robot/.venv/bin/python"
    $PY sim/getup_v9_study.py variant --base new --shoulder-dz -50.6 --tag sh_v8
    $PY sim/getup_v9_study.py run --xml new --start supine --seq supine_ikc
    $PY sim/getup_v9_study.py run --xml build/v6/sim/study_sh_v8.xml --seq supine_ikc --conds search
    $PY sim/getup_v9_study.py handover --xml new --step 5
    $PY sim/getup_v9_study.py handover --xml new --range hip_pitch=-140,30 --range knee=-150,0 \\
            --range ankle=-55,55 --range elbow=-150,90 --report-collisions
    $PY sim/getup_v9_study.py pose --xml new --set hip_pitch=-110 --set knee=-130 --set ankle=-35 --set shoulder=30

'new' / 'old' are accepted for --xml / --base: the v9 plant of this worktree and
the v8 plant of /home/claw/code/robot.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import multiprocessing as mp
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
os.environ.setdefault("MUJOCO_GL", "cgl" if sys.platform == "darwin" else "egl")
# `run --film` renders off-screen. On mira that is the CPU (Mesa llvmpipe), never the
# shared NVIDIA GPU: docs/assembly.md's recipe, set before mujoco loads libEGL. A caller
# that exports its own __EGL_VENDOR_LIBRARY_FILENAMES / EGL_PLATFORM / LIBGL_ALWAYS_SOFTWARE
# keeps them. Nothing else in this tool opens a GL context.
MESA_EGL_VENDOR = "/usr/share/glvnd/egl_vendor.d/50_mesa.json"
if os.environ.get("MUJOCO_GL") == "egl" and os.path.exists(MESA_EGL_VENDOR):
    os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", MESA_EGL_VENDOR)
    os.environ.setdefault("EGL_PLATFORM", "surfaceless")
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")

import numpy as np  # noqa: E402
import mujoco  # noqa: E402

import getup_ref_analytic as A  # noqa: E402
import getup_v6 as G  # noqa: E402

NEW_XML = os.path.join(HERE, "..", "build", "v6", "sim", "bimo_biped_v6ar.xml")
OLD_XML = "/home/claw/code/robot/build/v6/sim/bimo_biped_v6ar.xml"
SIDES = "LR"
LEG_ROLES = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll")
ARM_ROLES = ("shoulder", "elbow")
MIRROR = ("hip_yaw", "hip_roll", "ankle_roll")      # roles whose R value is -L for a symmetric pose
FLAT_COS = math.cos(math.radians(3.0))               # both soles within 3 deg of level
PEN_TOL = 0.003                                      # 3 mm
STALL = dict(hip_pitch=G.SERVOS["sts3215"]["stall"], knee=G.SERVOS["sts3250"]["stall"],
             ankle=G.SERVOS["sts3215"]["stall"], shoulder=G.SERVOS["sts3215"]["stall"],
             elbow=G.SERVOS["sts3215"]["stall"])
GRAV = 9.81
# plain ints: `np.int32 in (mjtGeom, ...)` is False (the enum's __eq__ does not take numpy ints)
PRIM = tuple(int(t) for t in (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_CAPSULE,
                              mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_ELLIPSOID))


def resolve_xml(s):
    if s == "new":
        return os.path.abspath(NEW_XML)
    if s == "old":
        return OLD_XML
    return os.path.abspath(s)


def expand(key, v):
    """an offset key -> {full joint name: deg}; roles go to both sides, the
    roll/yaw roles mirrored (R = -L)"""
    if key in LEG_ROLES or key in ARM_ROLES:
        return {f"{s}_{key}": (-v if (key in MIRROR and s == "R") else v) for s in SIDES}
    return {key: v}


def parse_kv(items, cast=float):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k.strip()] = cast(v)
    return out


def _lohi(v):
    lo, hi = (float(x) for x in v.split(","))
    return lo, hi


# =============================================================== variant
def _attr_re(name):
    return re.compile(rf'(?<=\s){name}="([^"]*)"')


def _get(ln, name):
    m_ = _attr_re(name).search(ln)
    return None if m_ is None else [float(x) for x in m_.group(1).split()]


def _set(ln, name, vals):
    txt = " ".join(f"{v:.5f}" for v in vals)
    if _attr_re(name).search(ln):
        return _attr_re(name).sub(f'{name}="{txt}"', ln, count=1)
    i = ln.rfind("/>") if ln.rstrip().endswith("/>") else ln.rfind(">")
    return ln[:i].rstrip() + f' {name}="{txt}"' + ln[i:]


def _shift_z(ln, dz, attr="pos"):
    v = _get(ln, attr) or [0.0, 0.0, 0.0]
    v[2] += dz
    return _set(ln, attr, v)


def _stretch(ln, dl):
    """a box hanging along -z: centre down by dl/2, half-length up by dl/2"""
    ln = _shift_z(ln, -0.5 * dl)
    s = _get(ln, "size")
    s[2] += 0.5 * dl
    return _set(ln, "size", s)


def make_variant(base, tag, shoulder_dz=0.0, fore_dl=0.0, upper_dl=0.0, ranges=None):
    """text-edit a built plant; dz/dl in metres; ranges {joint or role: (lo, hi) deg}.
    Returns (path, notes)."""
    src = open(base).read().split("\n")
    out = list(src)
    notes = []
    stack = []
    body_re = re.compile(r'<body\s+name="([^"]+)"')
    rng = {}
    for k, (lo, hi) in (ranges or {}).items():
        if k in LEG_ROLES or k in ARM_ROLES:
            for s in SIDES:
                rng[f"{s}_{k}"] = (-hi, -lo) if (k in MIRROR and s == "R") else (lo, hi)
        else:
            rng[k] = (lo, hi)
    done_rng = set()
    for i, ln in enumerate(src):
        mb = body_re.search(ln)
        parent = stack[-1] if stack else ""
        if mb:
            name = mb.group(1)
            if shoulder_dz and name in ("L_arm", "R_arm"):
                out[i] = _shift_z(out[i], shoulder_dz)
                j = i - 1
                while j >= 0 and (not src[j].strip() or src[j].strip().startswith("<!--")):
                    j -= 1
                assert 'class="servo"' in src[j] and 'mass="0.055"' in src[j] and src[j].strip().startswith("<geom"), \
                    f"no shoulder servo box right before {name}: {src[j]!r}"
                out[j] = _shift_z(out[j], shoulder_dz)
                notes.append(f"{name} body + its shoulder servo box z {shoulder_dz*1e3:+.1f} mm")
            if upper_dl and name.endswith("_forearm"):
                out[i] = _shift_z(out[i], -upper_dl)
                notes.append(f"{name} body z {-upper_dl*1e3:+.1f} mm")
            if not ln.rstrip().endswith("/>"):
                stack.append(name)
            continue
        if "</body>" in ln:
            stack.pop()
            continue
        s = ln.strip()
        if shoulder_dz:
            if 'name="girdle"' in s:
                out[i] = _shift_z(out[i], shoulder_dz); notes.append("girdle box")
            elif parent == "torso" and s.startswith("<geom") and 'class="cad"' in s and "shoulder" in s:
                out[i] = _shift_z(out[i], shoulder_dz)
                notes.append(re.search(r'name="([^"]+)"', s).group(1) + " (visual)")
        if fore_dl and parent.endswith("_forearm") and s.startswith("<geom"):
            if 'type="sphere"' in s:
                out[i] = _shift_z(out[i], -fore_dl); notes.append(f"{parent} hand sphere")
            elif 'class="fallcol"' in s and 'type="box"' in s:
                out[i] = _stretch(out[i], fore_dl); notes.append(f"{parent} fallcol box")
        if upper_dl and parent.endswith("_arm") and s.startswith("<geom"):
            if 'class="servo"' in s:
                out[i] = _shift_z(out[i], -upper_dl); notes.append(f"{parent} elbow servo box")
            elif 'class="cad"' in s and "servo_elbow" in s:
                out[i] = _shift_z(out[i], -upper_dl); notes.append(f"{parent} elbow servo mesh (visual)")
            elif 'class="fallcol"' in s and 'type="box"' in s:
                out[i] = _stretch(out[i], upper_dl); notes.append(f"{parent} fallcol box")
        if rng:
            mj = re.search(r'<joint\s+name="([^"]+)"', s)
            if mj and mj.group(1) in rng:
                lo, hi = rng[mj.group(1)]
                out[i] = _set(out[i], "range", [lo, hi]); done_rng.add(("joint", mj.group(1)))
            ma = re.search(r'<position\s+name="([^"]+)"\s+joint="([^"]+)"', s)
            if ma and ma.group(2) in rng and "ctrlrange" in s:
                lo, hi = rng[ma.group(2)]
                out[i] = _set(out[i], "ctrlrange", [math.radians(lo), math.radians(hi)])
                done_rng.add(("ctrl", ma.group(2)))
    for j in rng:
        if ("joint", j) not in done_rng:
            raise SystemExit(f"--range: joint {j} not found")
        notes.append(f"{j} range {rng[j][0]:g}..{rng[j][1]:g} deg"
                     + (" + ctrlrange" if ("ctrl", j) in done_rng else " (no ctrlrange on its actuator)"))
    path = os.path.join(os.path.dirname(os.path.abspath(base)), f"study_{tag}.xml")
    with open(path, "w") as f:
        f.write("\n".join(out))
    return path, notes


def sidecar_path(xml):
    return os.path.splitext(os.path.abspath(xml))[0] + ".json"


def tick_centers(xml):
    """{joint: deg} from a variant's sidecar (empty for any other plant)"""
    p = sidecar_path(xml)
    if not os.path.exists(p):
        return {}
    return {k: float(v) for k, v in json.load(open(p)).get("tick_center", {}).items()}


def plant_summary(xml):
    """total mass, shoulder anchor z (zero pose, torso at its built height),
    straight-arm reach (hand-sphere centre to shoulder anchor)"""
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    d.qpos[:] = 0.0
    d.qpos[:7] = m.qpos0[:7]
    mujoco.mj_kinematics(m, d)
    js = m.joint("L_shoulder").id
    hand = _hand_geoms(m)["L"]
    an = d.xanchor[js]
    return dict(mass=float(m.body_mass.sum()), shoulder_z=float(an[2]),
                shoulder_z_torso=float(an[2] - d.xpos[m.body("torso").id][2]),
                reach=float(np.linalg.norm(d.geom_xpos[hand] - an)))


def cmd_variant(a):
    base = resolve_xml(a.base)
    ranges = {k: _lohi(v) for k, v in parse_kv(a.range, str).items()}
    for k, (lo, hi) in ranges.items():
        if not lo < hi:
            raise SystemExit(f"--range {k}: lo must be < hi")
        if hi - lo > 355.0:
            # MuJoCo itself is fine with it (hinge qpos is unwrapped; a -90..300 limit was checked
            # to hold at 300 under a constant torque), but the servo is single-turn
            print(f"  WARNING --range {k}={lo:g},{hi:g} spans {hi-lo:g} deg: a single-turn STS servo (4096 ticks = "
                  f"360 deg) serves at most its tick window (centre +-180); targets beyond it are clamped. MuJoCo "
                  f"accepts the range (unwrapped hinge).")
    tc = {}
    for k, v in parse_kv(a.tick_center).items():
        tc.update(expand(k, v))
    path, notes = make_variant(base, a.tag, a.shoulder_dz * 1e-3, a.fore_dl * 1e-3, a.upper_dl * 1e-3, ranges)
    mv = mujoco.MjModel.from_xml_path(path)
    for j, c in tc.items():
        try:
            lo, hi = np.degrees(mv.jnt_range[mv.joint(j).id])
        except KeyError:
            raise SystemExit(f"--tick-center: no joint {j}")
        if lo < c - 180.0 or hi > c + 180.0:
            print(f"  WARNING {j}: range {lo:g}..{hi:g} is not inside the tick window {c-180:g}..{c+180:g}; "
                  f"targets outside the window are clamped to its edge")
    side = dict(base=base, tag=a.tag, shoulder_dz_mm=a.shoulder_dz, fore_dl_mm=a.fore_dl, upper_dl_mm=a.upper_dl,
                range={k: list(v) for k, v in ranges.items()}, tick_center=tc)
    with open(sidecar_path(path), "w") as f:
        json.dump(side, f, indent=1)
    print(path)
    print(f"  sidecar {sidecar_path(path)}" + (f": tick centres {tc} (run re-zeroes those servos' 0..4095 window "
                                                f"to centre +-180)" if tc else ""))
    for n in notes:
        print("  edited:", n)
    for tag, x in (("base", base), ("variant", path)):
        s = plant_summary(x)
        print(f"  {tag:8s} mass {s['mass']:.4f} kg  shoulder anchor z {s['shoulder_z']:.5f} m "
              f"(torso frame {s['shoulder_z_torso']:+.5f})  straight-arm reach {s['reach']:.4f} m")
    if a.range:
        from walker_env import policy_range
        m = mujoco.MjModel.from_xml_path(path)
        lo, hi = policy_range(m)
        names = [m.actuator(i).name for i in range(m.nu)]
        for i, n in enumerate(names):
            j = m.actuator_trnid[i, 0]
            if any(n == k or n.endswith("_" + k) for k in parse_kv(a.range, str)):
                print(f"  {n}: jnt_range {np.degrees(m.jnt_range[j]).round(1)}  env command clip (policy_range) "
                      f"{math.degrees(lo[i]):.1f}..{math.degrees(hi[i]):.1f}  (the tick quantiser also clamps to the "
                      f"servo's tick window, centre +-180)")


# =============================================================== kinematic model
def _hand_geoms(m):
    out = {}
    for s in SIDES:
        b = m.body(f"{s}_forearm").id
        out[s] = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b
                  and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE][0]
    return out


def _qmat(q):
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, np.asarray(q, float))
    return r.reshape(3, 3)


def _rax(axis, ang):
    """(N,) angles about a unit axis -> (N,3,3) (Rodrigues)"""
    ax = np.asarray(axis, float)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    s, c = np.sin(ang)[:, None, None], np.cos(ang)[:, None, None]
    return np.eye(3)[None] + s * K[None] + (1 - c) * (K @ K)[None]


def lowest_z(gtype, size, p, R):
    """lowest world z of primitive geoms; p (N,3), R (N,3,3) (or single)"""
    p = np.atleast_2d(p); R = R.reshape(-1, 3, 3)
    r2 = R[:, 2, :]                                     # world z row: z-components of the geom axes
    gtype = int(gtype)
    if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
        return p[:, 2] - (np.abs(r2) * size[None, :3]).sum(1)
    if gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
        return p[:, 2] - size[0]
    if gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
        return p[:, 2] - np.abs(r2[:, 2]) * size[1] - size[0]
    if gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
        return p[:, 2] - np.abs(r2[:, 2]) * size[1] - size[0] * np.sqrt(np.clip(1 - r2[:, 2] ** 2, 0, 1))
    return p[:, 2] - np.sqrt(((r2 * size[None, :3]) ** 2).sum(1))     # ellipsoid


class Plant:
    """one model + the geometry bookkeeping of this study"""

    def __init__(self, xml):
        self.xml = xml
        m = self.m = mujoco.MjModel.from_xml_path(xml)
        d = self.d = mujoco.MjData(m)
        self.qadr = {m.joint(j).name: int(m.jnt_qposadr[j]) for j in range(m.njnt)
                     if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE}
        self.jrange = {m.joint(j).name: np.degrees(m.jnt_range[j]) for j in range(m.njnt)
                       if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE and m.jnt_limited[j]}
        self.torso = m.body("torso").id
        self.sole = (m.geom("L_sole").id, m.geom("R_sole").id)
        self.sole_hl = float(m.geom_size[self.sole[0]][0])
        self.sole_hz = float(m.geom_size[self.sole[0]][2])
        self.hand = _hand_geoms(m)
        self.hand_r = float(m.geom_size[self.hand["L"]][0])
        self.bname = [m.body(b).name for b in range(m.nbody)]
        self.gname = [m.geom(g).name or f"{self.bname[m.geom_bodyid[g]]}#{g}" for g in range(m.ngeom)]
        # rigid links: a body without a joint belongs to its parent's link
        link = list(range(m.nbody))
        for b in range(1, m.nbody):
            if m.body_jntnum[b] == 0:
                link[b] = link[m.body_parentid[b]]
        self.link = link
        self.side = [n[0] if n[:2] in ("L_", "R_") else "C" for n in self.bname]
        self.arm_b = {s: (m.body(f"{s}_arm").id, m.body(f"{s}_forearm").id) for s in SIDES}
        self.arm_set = {b for s in SIDES for b in self.arm_b[s]}
        self.foot_set = {m.body(f"{s}_foot").id for s in SIDES}
        in_pair = set(m.pair_geom1) | set(m.pair_geom2)
        prox, kind = [], {}
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == 0 or m.geom_type[g] not in PRIM or g in self.sole:
                continue
            nm = m.geom(g).name
            if "_pad_" in nm or m.geom_size[g][:1].max() < 0.003:
                continue
            if m.geom_contype[g] or m.geom_conaffinity[g] or g in in_pair:
                kind[g] = "col"
            elif m.geom_group[g] == 3:
                kind[g] = "struct"
            else:
                continue
            prox.append(g)
        self.prox, self.prox_kind = np.array(prox), kind
        self.cad = np.array([g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                             and m.geom_bodyid[g] != 0])
        self._ft = np.zeros(6)
        self.pairs = self._pairs(self.prox)
        self.base = self._base(self.pairs)
        self._cad_pairs = None

    # ---------------------------------------------------------------- pairs
    def _pairs(self, geoms):
        m = self.m
        rows = []
        for g1, g2 in itertools.combinations(geoms, 2):
            l1, l2 = self.link[m.geom_bodyid[g1]], self.link[m.geom_bodyid[g2]]
            if l1 == l2:
                continue
            p1, p2 = self.link[m.body_parentid[l1]], self.link[m.body_parentid[l2]]
            jn = -1
            if p1 == l2:
                jn = int(m.body_jntadr[l1])
            elif p2 == l1:
                jn = int(m.body_jntadr[l2])
            rows.append((g1, g2, l1, l2, jn))
        return np.array(rows, dtype=int).reshape(-1, 5)

    def sym_mask(self, P):
        """symmetric-pose subset: L side + centre, plus left leg vs right leg"""
        s1 = np.array([self.side[b] for b in P[:, 2]]); s2 = np.array([self.side[b] for b in P[:, 3]])
        arm = np.array([(a in self.arm_set) or (b in self.arm_set) for a, b in P[:, 2:4]])
        lr = ((s1 == "L") & (s2 == "R")) | ((s1 == "R") & (s2 == "L"))
        return ((s1 != "R") & (s2 != "R")) | (lr & ~arm)

    def arm_mask(self, P):
        return np.array([(a in self.arm_set) or (b in self.arm_set) for a, b in P[:, 2:4]])

    def _dist(self, P):
        m, d = self.m, self.d
        g1, g2 = P[:, 0], P[:, 1]
        cd = np.linalg.norm(d.geom_xpos[g1] - d.geom_xpos[g2], axis=1)
        out = np.full(len(P), np.inf)
        for i in np.nonzero(cd < m.geom_rbound[g1] + m.geom_rbound[g2] + 1e-3)[0]:
            out[i] = mujoco.mj_geomDistance(m, d, int(g1[i]), int(g2[i]), 0.001, self._ft)
        return out

    def _base(self, P):
        self.set_q({})
        return np.maximum(0.0, -self._dist(P))

    def set_q(self, q, root=None):
        """q {joint: deg}; root (pos3, quat4) or identity at the origin; runs mj_kinematics"""
        d = self.d
        d.qpos[:] = 0.0
        if root is None:
            d.qpos[3] = 1.0
        else:
            d.qpos[0:3], d.qpos[3:7] = root
        for k, v in q.items():
            d.qpos[self.qadr[k]] = math.radians(v)
        mujoco.mj_kinematics(self.m, d)

    def self_pen(self, q, P, base):
        """excess penetration (m) per pair at pose q (see the module doc)"""
        self.set_q(q)
        pen = np.maximum(0.0, -self._dist(P))
        exc = np.where(P[:, 4] < 0, np.maximum(0.0, pen - base), 0.0)
        adj = np.nonzero(P[:, 4] >= 0)[0]
        if len(adj):
            by_j = {}
            for i in adj:
                by_j.setdefault(int(P[i, 4]), []).append(i)
            for j, idx in by_j.items():
                jn = self.m.joint(j).name
                v = q.get(jn, 0.0)
                lo, hi = self.jrange.get(jn, (-1e9, 1e9))
                if lo <= v <= hi:
                    continue
                qc = dict(q); qc[jn] = min(max(v, lo), hi)
                self.set_q(qc)
                pc = np.maximum(0.0, -self._dist(P[idx]))
                exc[idx] = np.maximum(0.0, pen[idx] - pc)
            self.set_q(q)
        return exc

    def cad_pairs(self):
        if self._cad_pairs is None:
            P = self._pairs(self.cad)
            self._cad_pairs = (P, self._base(P))
        return self._cad_pairs

    # ---------------------------------------------------------------- placement
    def place(self, q):
        """sagittal levelling (A._levelled_pose's rotation about y) and the sole
        bottoms on z = 0, mean sole centre at x = y = 0. Returns min over the two
        soles of the world-z of the sole normal (1 = flat)."""
        d = self.d
        self.set_q(q)
        sx = d.geom_xmat[self.sole[0]].reshape(3, 3)[:, 0]
        th = math.atan2(sx[2], sx[0])
        quat = np.array([math.cos(th / 2), 0.0, math.sin(th / 2), 0.0])
        self.set_q(q, (np.zeros(3), quat))
        c0 = 0.5 * (d.geom_xpos[self.sole[0]] + d.geom_xpos[self.sole[1]])
        self.set_q(q, (np.array([-c0[0], -c0[1], -c0[2] + self.sole_hz]), quat))
        return float(min(d.geom_xmat[g][8] for g in self.sole))

    def out_of_range(self, q):
        out = []
        for k, v in q.items():
            if k in self.jrange:
                lo, hi = self.jrange[k]
                if v < lo - 1e-6:
                    out.append((k, v - lo))
                elif v > hi + 1e-6:
                    out.append((k, v - hi))
        return out

    def mesh_lowest(self, g):
        m, d = self.m, self.d
        mid = m.geom_dataid[g]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[a:a + n]
        return float((d.geom_xpos[g][2] + v @ d.geom_xmat[g].reshape(3, 3)[2]).min())


# =============================================================== handover
class ArmFK:
    """vectorised forward kinematics of both arms over an arm grid, from the
    current torso pose in plant.d"""

    def __init__(self, P: Plant, sh, el):
        m = P.m
        self.P = P
        self.sh, self.el = sh, el                       # (N,) deg
        self.side = {}
        for s in SIDES:
            ba, bf = P.arm_b[s]
            ja, jf = int(m.body_jntadr[ba]), int(m.body_jntadr[bf])
            Ra_j = _rax(m.jnt_axis[ja], np.radians(sh) - m.qpos0[m.jnt_qposadr[ja]])
            Rf_j = _rax(m.jnt_axis[jf], np.radians(el) - m.qpos0[m.jnt_qposadr[jf]])
            geoms = [g for g in P.prox if m.geom_bodyid[g] in (ba, bf)]
            self.side[s] = dict(ba=ba, bf=bf, ja=ja, jf=jf, Ra_j=Ra_j, Rf_j=Rf_j, geoms=geoms,
                                Qa=_qmat(m.body_quat[ba]), Qf=_qmat(m.body_quat[bf]))

    def eval(self):
        m, d = self.P.m, self.P.d
        Rt = d.xmat[self.P.torso].reshape(3, 3); pt = d.xpos[self.P.torso]
        out = {}
        for s, k in self.side.items():
            ba, bf = k["ba"], k["bf"]
            Ra0 = Rt @ k["Qa"]
            Ra = np.einsum("ij,njk->nik", Ra0, k["Ra_j"])
            jpa = m.jnt_pos[k["ja"]]
            pa = pt + Rt @ m.body_pos[ba] + Ra0 @ jpa - Ra @ jpa
            Rf0 = Ra @ k["Qf"]
            Rf = Rf0 @ k["Rf_j"]
            jpf = m.jnt_pos[k["jf"]]
            pf = pa + Ra @ m.body_pos[bf] + Rf0 @ jpf - Rf @ jpf
            R = {ba: Ra, bf: Rf}; p = {ba: pa, bf: pf}
            g = {}
            for gid in k["geoms"]:
                b = m.geom_bodyid[gid]
                pg = p[b] + R[b] @ m.geom_pos[gid]
                Rg = R[b] @ _qmat(m.geom_quat[gid])
                g[gid] = (pg, lowest_z(m.geom_type[gid], m.geom_size[gid], pg, Rg))
            out[s] = dict(pa=pa + Ra @ jpa, pf=pf + Rf @ jpf, ca=pa + Ra @ m.body_ipos[ba],
                          cf=pf + Rf @ m.body_ipos[bf], ma=m.body_mass[ba], mf=m.body_mass[bf], g=g)
        return out


_W = {}


def _ho_init(cfg):
    P = Plant(cfg["xml"])
    sh, el = np.meshgrid(cfg["sh"], cfg["el"], indexing="ij")
    fk = ArmFK(P, sh.ravel(), el.ravel())
    m = P.m
    P_sym = P.pairs[P.sym_mask(P.pairs)]
    base_sym = P.base[P.sym_mask(P.pairs)]
    am = P.arm_mask(P_sym)
    # arm pairs only for the L arm (the R arm mirrors it)
    la = set(P.arm_b["L"])
    l_arm = np.array([(a in la) or (b in la) for a, b in P_sym[:, 2:4]], bool)
    keep = {}
    nonarm = [b for b in range(1, m.nbody) if b not in P.arm_set]
    for jn in ("hip_pitch", "knee", "ankle"):
        distal = set()
        for s in SIDES:
            b0 = m.jnt_bodyid[m.joint(f"{s}_{jn}").id]
            distal |= {b for b in range(1, m.nbody) if A._is_desc(m, b, b0)}
        keep[jn] = np.array([b not in distal for b in nonarm])
    floor_geoms = [g for g in P.prox if m.geom_bodyid[g] not in P.arm_set | P.foot_set]
    _W.update(P=P, fk=fk, cfg=cfg, legP=P_sym[~am], legB=base_sym[~am], armP=P_sym[l_arm & am],
              armB=base_sym[l_arm & am], keep=keep, nonarm=np.array(nonarm), floor_geoms=floor_geoms)


def _pair_str(P, row, exc):
    g1, g2 = int(row[0]), int(row[1])
    return f"{exc*1e3:.1f}mm {P.gname[g1]}({P.bname[row[2]]})/{P.gname[g2]}({P.bname[row[3]]})"


def _ho_leg(leg):
    """one leg pose: placement, leg-only checks, the arm grid. Returns stats,
    candidates and the per-class best clearance"""
    W, (hip, knee, ankle) = _W, leg
    P, cfg, m, d = _W["P"], _W["cfg"], _W["P"].m, _W["P"].d
    q = {}
    for s in SIDES:
        q.update({f"{s}_hip_pitch": hip, f"{s}_knee": knee, f"{s}_ankle": ankle, f"{s}_shoulder": 0.0,
                  f"{s}_elbow": 0.0})
    for k, v in cfg["fix"].items():
        q.update(expand(k, v))
    res = dict(leg=leg, flat=False, floor_ok=False, self_ok=False, com_any=False, n_com=0, cands=[], best={})
    flat = P.place(q)
    if flat < FLAT_COS:
        return res
    res["flat"] = True
    # floor penetration of the non-arm, non-foot proxies
    lows = [(lowest_z(m.geom_type[g], m.geom_size[g], d.geom_xpos[g], d.geom_xmat[g])[0], g)
            for g in W["floor_geoms"]]
    fl, fg = min(lows)
    leg_floor = max(0.0, -fl)
    if leg_floor > PEN_TOL:
        return res
    res["floor_ok"] = True
    nonarm = W["nonarm"]
    ms = m.body_mass[nonarm]
    xs = d.xipos[nonarm, 0]
    M = m.body_mass[1:].sum()
    cx, margin = cfg["cx"], cfg["margin"]
    # prefilter with the arms hanging (this placement has shoulder = elbow = 0):
    # the arms are ~10 % of the mass, they cannot move the CoM 40 mm
    com_hang = float((m.body_mass[1:] * d.xipos[1:, 0]).sum() / M)
    if abs(com_hang - cx) > margin + 0.040:
        return res
    arms = W["fk"].eval()
    # whole-body CoM x over the arm grid
    mx = (ms * xs).sum() + sum(a["ma"] * a["ca"][:, 0] + a["mf"] * a["cf"][:, 0] for a in arms.values())
    com_x = mx / M
    if np.abs(com_x - cx).min() > margin:
        return res
    L = arms["L"]
    hand = P.hand["L"]
    hand_low = L["g"][hand][1]
    hand_x = L["g"][hand][0][:, 0]
    worst_arm = np.max([np.maximum(0.0, -v[1]) for g, v in L["g"].items() if g != hand], axis=0) \
        - np.maximum(0.0, -hand_low)
    com_ok = (np.abs(com_x - cx) <= margin) & (worst_arm <= PEN_TOL)
    if not com_ok.any():
        return res
    # gravity torques: legs (A._levelled_pose's method, + the arms' moment), arms hanging free
    tau = {}
    for jn in ("hip_pitch", "knee", "ankle"):
        jx = d.xanchor[m.joint(f"L_{jn}").id][0]
        kk = W["keep"][jn]
        s_ = (ms[kk] * (xs[kk] - jx)).sum() + sum(a["ma"] * (a["ca"][:, 0] - jx) + a["mf"] * (a["cf"][:, 0] - jx)
                                                for a in arms.values())
        tau[jn] = np.abs(0.5 * GRAV * s_) / STALL[jn]
    tau["shoulder"] = np.abs(GRAV * (L["ma"] * (L["ca"][:, 0] - L["pa"][:, 0]) + L["mf"] * (L["cf"][:, 0] - L["pa"][:, 0]))) \
        / STALL["shoulder"]
    tau["elbow"] = np.abs(GRAV * L["mf"] * (L["cf"][:, 0] - L["pf"][:, 0])) / STALL["elbow"]
    rmax = np.max(np.stack([tau[k] for k in tau]), axis=0)
    cls = np.where(hand_x < -P.sole_hl, 0, np.where(hand_x > P.sole_hl, 2, 1))
    sh_z = float(d.xanchor[m.joint("L_shoulder").id][2])
    Rt = d.xmat[P.torso].reshape(3, 3)
    pitch = math.degrees(math.atan2(Rt[0, 2], Rt[2, 2]))
    pelvis = float(d.xpos[P.torso][2])
    fk = W["fk"]
    # leg-only self-collision (once per leg pose; self_pen re-poses plant.d, so
    # everything read from the placed pose is read above this line)
    exc_leg = P.self_pen(q, W["legP"], W["legB"])
    il = int(np.argmax(exc_leg)) if len(exc_leg) else -1
    leg_self = float(exc_leg[il]) if il >= 0 else 0.0
    if leg_self > PEN_TOL and not cfg["report"]:
        return res
    res["self_ok"] = leg_self <= PEN_TOL
    res["com_any"] = True
    res["n_com"] = int(com_ok.sum())
    leg_oor = P.out_of_range({k: v for k, v in q.items() if not k.endswith(("shoulder", "elbow"))})

    def info(i, exc_arm=None):
        qa = {f"L_shoulder": float(fk.sh[i]), "L_elbow": float(fk.el[i])}
        oor = leg_oor + P.out_of_range(qa)
        e = dict(hip=hip, knee=knee, ankle=ankle, shoulder=float(fk.sh[i]), elbow=float(fk.el[i]),
                 fix=cfg["fix"], cls=["BEHIND", "BESIDE", "FRONT"][cls[i]], com_x=float(com_x[i]),
                 pelvis_z=pelvis, hand_low=float(hand_low[i]), hand_x=float(hand_x[i]), shoulder_z=sh_z,
                 pitch=pitch, r=float(rmax[i]), tau={k: float(v[i]) for k, v in tau.items()},
                 oor=[(k, round(v, 1)) for k, v in oor], floor_pen=leg_floor, floor_geom=P.gname[fg],
                 arm_floor_rel=float(max(0.0, worst_arm[i])))
        sp = [(leg_self, W["legP"][il] if il >= 0 else None)]
        if exc_arm is not None and len(exc_arm):
            ia = int(np.argmax(exc_arm))
            sp.append((float(exc_arm[ia]), W["armP"][ia]))
        v, row = max(sp, key=lambda t: t[0])
        e["self_pen"] = v
        e["self_pair"] = _pair_str(P, row, v) if (row is not None and v > 0) else ""
        return e

    def arm_check(i):
        qq = dict(q); qq["L_shoulder"] = float(fk.sh[i]); qq["L_elbow"] = float(fk.el[i])
        qq["R_shoulder"] = qq["L_shoulder"]; qq["R_elbow"] = qq["L_elbow"]
        return P.self_pen(qq, W["armP"], W["armB"])

    sink, touch = cfg["sink"], cfg["touch"]
    reach_ok = com_ok & (hand_low >= -sink)
    cand = reach_ok & (hand_low <= touch)
    for i in np.nonzero(cand)[0]:
        ex = arm_check(i)
        worst = max(leg_self, float(ex.max()) if len(ex) else 0.0)
        if worst > PEN_TOL and not cfg["report"]:
            continue
        res["cands"].append(info(i, ex))
    # reach deficit: per class, the lowest collision-free hand among the
    # CoM-over-sole arm poses (only for leg poses that are themselves clean)
    if leg_self <= PEN_TOL:
        for c in range(3):
            idx = np.nonzero(reach_ok & (cls == c))[0]
            for i in idx[np.argsort(hand_low[idx])][:400]:
                ex = arm_check(i)
                if (float(ex.max()) if len(ex) else 0.0) <= PEN_TOL:
                    res["best"][c] = (float(hand_low[i]), info(i, ex))
                    break
    return res


def _fmt_cand(e):
    oor = ",".join(f"{k}{v:+.0f}" for k, v in e["oor"]) or "-"
    t = e["tau"]
    return (f"h{e['hip']:5.0f} k{e['knee']:5.0f} a{e['ankle']:4.0f} | sh{e['shoulder']:5.0f} el{e['elbow']:5.0f} | "
            f"com{e['com_x']*1e3:+4.0f}mm pz{e['pelvis_z']:.3f} shz{e['shoulder_z']:.3f} pitch{e['pitch']:+4.0f} | "
            f"hand z{e['hand_low']*1e3:+4.0f} x{e['hand_x']*1e3:+5.0f}mm | r{e['r']:.2f} (hip{t['hip_pitch']:.2f} "
            f"kn{t['knee']:.2f} an{t['ankle']:.2f} sh{t['shoulder']:.2f} el{t['elbow']:.2f}) | oor {oor} | "
            f"self {e['self_pen']*1e3:.1f}mm {e['self_pair'].split(' ', 1)[-1] if e['self_pair'] else ''} | "
            f"floor {e['floor_pen']*1e3:.1f}mm")


def _selftest(P: Plant):
    """the vectorised arm FK against mj_kinematics; the leg torques against A._levelled_pose"""
    rng = np.random.default_rng(0)
    sh = rng.uniform(-90, 200, 5); el = rng.uniform(-100, 10, 5)
    fk = ArmFK(P, sh, el)
    q0 = {"L_hip_pitch": -60.0, "R_hip_pitch": -60.0, "L_knee": -80.0, "R_knee": -80.0}
    P.set_q(q0, (np.array([0.01, 0.0, 0.2]), np.array([0.96, 0.0, 0.28, 0.0]) / np.linalg.norm([0.96, 0.28])))
    out = fk.eval()
    for i in range(5):
        q = dict(q0, L_shoulder=sh[i], L_elbow=el[i], R_shoulder=sh[i], R_elbow=el[i])
        P.set_q(q, (np.array([0.01, 0.0, 0.2]), np.array([0.96, 0.0, 0.28, 0.0]) / np.linalg.norm([0.96, 0.28])))
        for s in SIDES:
            h = P.hand[s]
            err = np.abs(out[s]["g"][h][0][i] - P.d.geom_xpos[h]).max()
            err = max(err, np.abs(out[s]["cf"][i] - P.d.xipos[P.arm_b[s][1]]).max())
            assert err < 1e-9, f"arm FK mismatch {err}"
    m = mujoco.MjModel.from_xml_path(P.xml)
    d = mujoco.MjData(m)
    cfg = dict(xml=P.xml, sh=np.array([60.0]), el=np.array([0.0]), fix={}, cx=0.0, margin=1.0, sink=1.0, touch=1.0,
               report=True)
    _ho_init(cfg)
    n = 0
    for leg in ((-120.0, -130.0, -25.0), (-90.0, -100.0, -30.0), (-60.0, -70.0, -20.0)):
        ref = A._levelled_pose(m, d, *leg, arms=A.REST)
        r = _ho_leg(leg)
        e = r["cands"][0] if r["cands"] else None
        if e is None or ref is None:
            continue
        assert abs(e["com_x"] - ref["dx"]) < 1e-6 and abs(e["pelvis_z"] - P.sole_hz - ref["h"]) < 1e-6, (e, ref)
        for k in ("hip_pitch", "knee", "ankle"):
            assert abs(e["tau"][k] - ref["tau"][k]) < 1e-6, (k, e["tau"], ref["tau"])
        n += 1
    assert n, "self-test: no pose compared against A._levelled_pose"
    _W.clear()


def cmd_handover(a):
    xml = resolve_xml(a.xml)
    rg = dict(hip_pitch=(-120.0, 0.0), knee=(-130.0, 0.0), ankle=(-40.0, 40.0), shoulder=(-90.0, 200.0),
              elbow=(-100.0, 10.0))
    for k, v in parse_kv(a.range, str).items():
        if k not in rg:
            raise SystemExit(f"--range: role {k} not in {list(rg)}")
        rg[k] = _lohi(v)
    fix = parse_kv(a.fix)
    for k in fix:
        if k not in MIRROR:
            raise SystemExit(f"--fix: role {k} not in {MIRROR}")
    ax = {k: np.arange(lo, hi + 1e-9, a.step) for k, (lo, hi) in rg.items()}
    P = Plant(xml)
    if not fix:
        _selftest(P)
    s = plant_summary(xml)
    legs = list(itertools.product(ax["hip_pitch"], ax["knee"], ax["ankle"]))
    cfg = dict(xml=xml, sh=ax["shoulder"], el=ax["elbow"], fix=fix, cx=a.cx, margin=a.margin, sink=a.sink,
               touch=a.touch, report=a.report_collisions)
    print(f"== handover {xml}\n   mass {s['mass']:.3f} kg, shoulder z (standing) {s['shoulder_z']:.4f}, "
          f"straight-arm reach {s['reach']:.4f}; sole half-length {P.sole_hl*1e3:.0f} mm (edges at +-{P.sole_hl*1e3:.0f} "
          f"mm from the sole centre)\n   grid " + "  ".join(f"{k} {lo:g}..{hi:g}" for k, (lo, hi) in rg.items())
          + f" step {a.step:g}; fix {fix or '-'}; CoM target {a.cx*1e3:+.0f} +- {a.margin*1e3:.0f} mm; touch <= "
          f"{a.touch*1e3:+.0f} mm, hand sink allowed {a.sink*1e3:.0f} mm; {len(legs)} leg x "
          f"{len(ax['shoulder'])*len(ax['elbow'])} arm poses; {'REPORT collisions' if a.report_collisions else 'reject self-pen > 3 mm'}")
    sym = P.pairs[P.sym_mask(P.pairs)]
    print(f"   self-collision pairs checked (symmetric subset): {len(sym)} "
          f"({int(P.arm_mask(sym).sum())} involving an arm); proxies {len(P.prox)} "
          f"({sum(1 for v in P.prox_kind.values() if v == 'struct')} structural, non-colliding in the plant)")
    t0 = time.time()
    ctx = mp.get_context("fork")
    with ctx.Pool(a.workers, initializer=_ho_init, initargs=(cfg,)) as pool:
        res = list(pool.imap_unordered(_ho_leg, legs, chunksize=16))
    n_flat = sum(r["flat"] for r in res); n_floor = sum(r["floor_ok"] for r in res)
    n_com_leg = sum(r["com_any"] for r in res); n_com = sum(r["n_com"] for r in res)
    cands = [c for r in res for c in r["cands"]]
    print(f"   {time.time()-t0:.0f} s. leg poses: {len(legs)}; soles flat {n_flat}; no floor penetration {n_floor}; "
          f"CoM over the soles for some arm pose {n_com_leg} ({sum(r['self_ok'] for r in res)} of them free of "
          f"leg self-penetration); (leg, arm) poses with the CoM over the soles: {n_com}")
    for c, name in enumerate(("BEHIND", "BESIDE", "FRONT")):
        cc = [e for e in cands if e["cls"] == name]
        clean = [e for e in cc if e["self_pen"] <= PEN_TOL]
        legs_c = {(e["hip"], e["knee"], e["ankle"]) for e in cc}
        print(f"\n-- {name}: {len(cc)} handover candidates on {len(legs_c)} leg poses"
              + (f" ({len(clean)} free of self-penetration > 3 mm)" if a.report_collisions else ""))
        cc.sort(key=lambda e: (e["self_pen"] > PEN_TOL, e["r"]))
        for e in cc[:a.top]:
            print("   " + _fmt_cand(e))
        best = [r["best"][c] for r in res if c in r["best"]]
        if best:
            v, e = min(best, key=lambda t: t[0])
            print(f"   reach: lowest collision-free hand over all CoM-over-sole poses {v*1e3:+.0f} mm "
                  f"({'REACHES the floor' if v <= a.touch else f'misses by {(v - a.touch)*1e3:.0f} mm'})\n      "
                  + _fmt_cand(e))
        else:
            print("   reach: no CoM-over-sole pose puts a hand on this side")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(dict(xml=xml, grid={k: list(v) for k, v in rg.items()}, fix=fix, cands=cands), f)
        print(f"\n{len(cands)} candidates -> {a.json}")


# =============================================================== pose
def cmd_pose(a):
    xml = resolve_xml(a.xml)
    P = Plant(xml)
    m, d = P.m, P.d
    q = {}
    for k, v in parse_kv(a.set).items():
        for j, x in expand(k, v).items():
            if j not in P.qadr:
                raise SystemExit(f"unknown joint {j}")
            q[j] = x
    print(f"== pose on {xml}\n   joints: " + " ".join(f"{k}={v:g}" for k, v in sorted(q.items())))
    oor = P.out_of_range(q)
    print("   beyond the XML range: " + (", ".join(f"{k} by {v:+.1f} deg (range {P.jrange[k][0]:g}..{P.jrange[k][1]:g})"
                                               for k, v in oor) or "none"))
    flat = P.place(q)
    placed = flat >= FLAT_COS
    if not placed:
        P.set_q(q)
        print(f"   soles NOT flat (worst sole tilt {math.degrees(math.acos(min(1, flat))):.1f} deg after levelling): "
              f"torso frame, torso origin at 0, heights below are not floor heights")
    else:
        print(f"   placed: soles levelled (worst tilt {math.degrees(math.acos(min(1, flat))):.1f} deg), bottoms on z=0, "
              f"x from the mean sole centre (sole edges at +-{P.sole_hl*1e3:.0f} mm)")
    pos_d = (d.qpos[:7].copy())
    Rt = d.xmat[P.torso].reshape(3, 3)
    mujoco.mj_comPos(m, d)
    com = d.subtree_com[P.torso].copy()
    sc = 0.5 * (d.geom_xpos[P.sole[0]] + d.geom_xpos[P.sole[1]])
    print(f"   CoM x {(com[0]-sc[0])*1e3:+.1f} mm vs the sole centre, CoM z {com[2]:.3f}; pelvis z {d.xpos[P.torso][2]:.3f}; "
          f"torso pitch {math.degrees(math.atan2(Rt[0, 2], Rt[2, 2])):+.1f} deg; shoulder z "
          f"{d.xanchor[m.joint('L_shoulder').id][2]:.3f}")
    for s in SIDES:
        h = P.hand[s]
        print(f"   {s} hand: lowest point z {(d.geom_xpos[h][2]-P.hand_r)*1e3:+.1f} mm, x {(d.geom_xpos[h][0]-sc[0])*1e3:+.1f} mm, "
              f"y {d.geom_xpos[h][1]*1e3:+.1f} mm")
    if placed:
        fl = []
        for g in P.prox:
            if m.geom_bodyid[g] in P.foot_set:
                continue
            z = lowest_z(m.geom_type[g], m.geom_size[g], d.geom_xpos[g], d.geom_xmat[g])[0]
            if z < 0:
                fl.append((z, P.gname[g], P.bname[m.geom_bodyid[g]]))
        fl_c = []
        for g in P.cad:
            if m.geom_bodyid[g] in P.foot_set:
                continue
            z = P.mesh_lowest(g)
            if z < 0:
                fl_c.append((z, P.gname[g], P.bname[m.geom_bodyid[g]]))
        print("   floor penetration (collision proxies, feet excluded): "
              + (", ".join(f"{n}({b}) {-z*1e3:.1f}mm" for z, n, b in sorted(fl)) or "none"))
        print("   floor penetration (CAD mesh vertices, feet excluded): "
              + (", ".join(f"{n}({b}) {-z*1e3:.1f}mm" for z, n, b in sorted(fl_c)) or "none"))
    exc = P.self_pen(q, P.pairs, P.base)
    idx = np.argsort(-exc)
    rows = [(exc[i], P.pairs[i]) for i in idx if exc[i] > a.min_mm * 1e-3]
    print(f"   self-penetration, collision proxies ({len(P.pairs)} pairs; beyond the zero-pose overlap, "
          f"adjacent links beyond the joint's stop): " + ("none" if not rows else ""))
    for v, row in rows:
        k1, k2 = P.prox_kind[int(row[0])], P.prox_kind[int(row[1])]
        print(f"     {_pair_str(P, row, v)}  [{k1}/{k2}{', adjacent' if row[4] >= 0 else ''}]")
    if not a.no_cad:
        CP, CB = P.cad_pairs()
        t0 = time.time()
        excc = P.self_pen(q, CP, CB)
        idx = np.argsort(-excc)
        rows = [(excc[i], CP[i]) for i in idx if excc[i] > a.min_mm * 1e-3]
        print(f"   self-penetration, CAD visual meshes as CONVEX HULLS ({len(CP)} pairs, {int((CB > 0).sum())} overlap "
              f"already in the zero pose; {time.time()-t0:.1f} s): " + ("none" if not rows else ""))
        for v, row in rows:
            print(f"     {_pair_str(P, row, v)}{'  [adjacent]' if row[4] >= 0 else ''}")
    P.set_q(q, (pos_d[:3], pos_d[3:7]))


# =============================================================== run
_ORIG_MAKE_ENV = A.make_env
_TC = {}                                  # {joint: deg} tick-window centres for the current run


def apply_tick_center(env, centers):
    """re-zeroed servo horns: centre the encoder window of the named servos on
    `centers` (deg). walker_env converts angles <-> ticks in ONE place,
    BimoWalkerEnv._quant_angle(rad, tick_dir, tick_ctr), which already windows
    each joint about its own centre (env._tick_ctr per servo for the goal
    ticks, env._tick_ctr_p per policy joint for the readback in _obs(); the
    shoulders natively at walker_env._TICK_CENTER_DEG, every other joint at 0).
    So nothing is wrapped: a sidecar centre equal to the env's native one is a
    no-op, and a different one overwrites that joint's entry in both arrays
    (rounded to whole ticks, as tick_center_vector rounds). The velocity
    quantisers (_quant_vel*) carry no angle window and are left alone.
    Returns {joint: (native deg, applied deg)} for the joints it changed."""
    from walker_env import _TICK_RAD
    names = list(env._servo_names)
    c = np.array(env._tick_ctr, dtype=np.float64).copy()
    changed = {}
    for j, deg in centers.items():
        i = names.index(j)
        want = round(math.radians(deg) / _TICK_RAD) * _TICK_RAD
        if want != c[i]:
            changed[j] = (math.degrees(c[i]), math.degrees(want))
            c[i] = want
    if changed:
        env._tick_ctr = c
        env._tick_ctr_p = np.asarray(env._p(c), dtype=np.float64).copy()
    return changed


def _make_env_tc(cond):
    env, p = _ORIG_MAKE_ENV(cond)
    if _TC:
        apply_tick_center(env, _TC)
    return env, p


def install_plant(xml):
    """point A at a plant, with its sidecar's tick centres (if any)"""
    A.XML = xml
    _TC.clear()
    _TC.update(tick_centers(xml))
    A.make_env = _make_env_tc


_PLANTS = {}


class ProxyCheck:
    """the `pose` proxy self-penetration check (all pairs, beyond the zero-pose
    overlap / beyond the joint stop) at an env's actual joint angles"""

    def __init__(self, xml, env_model, skip_physics=False):
        """skip_physics: drop the proxy pairs between two bodies that the plant's
        physics already collides through an explicit <pair> (left leg vs right
        leg): there the proxy boxes may overlap by the box-vs-capsule shape
        difference (~10 mm) while the physics' capsules are touching"""
        if xml not in _PLANTS:
            _PLANTS[xml] = Plant(xml)
        self.P = P = _PLANTS[xml]
        self.map = [(n, int(env_model.jnt_qposadr[env_model.joint(n).id])) for n in P.qadr]
        keep = np.ones(len(P.pairs), bool)
        if skip_physics:
            m = P.m
            phys = {frozenset((int(m.geom_bodyid[g1]), int(m.geom_bodyid[g2])))
                    for g1, g2 in zip(m.pair_geom1, m.pair_geom2)}
            keep = np.array([frozenset((int(a), int(b))) not in phys for a, b in P.pairs[:, 2:4]], bool)
        self.pairs, self.base = P.pairs[keep], P.base[keep]

    def __call__(self, d):
        """excess penetration (m) per pair of self.pairs"""
        q = {n: math.degrees(float(d.qpos[a])) for n, a in self.map}
        return self.P.self_pen(q, self.pairs, self.base)

    def pair(self, i, v):
        return _pair_str(self.P, self.pairs[i], v)


class Tracer:
    """A.run's log callback: per-key (and every `every` s) state lines.

    Sagittal quantities are in the WORLD frame along a fixed horizontal axis e:
    the horizontal direction from the mean sole centre to the torso origin at
    the start of the rollout (the head side when lying). com / hand = the CoM /
    the mean hand-sphere centre along e from the mean sole centre (same instant),
    hz = mean hand-centre height. pitch = angle of the torso z axis from world
    up (0 upright, 90 horizontal), + when it leans toward e; fr (world z of the
    torso x axis) says which side is down: + face up, - face down."""

    def __init__(self, every=None, stall_report=False, show=(), coll_xml=None, coll_every=5):
        self.every, self.env, self.n, self.label, self.rows = every, None, 0, None, []
        self.t_last = 0.0
        self.stall_report, self.show = stall_report, list(show)
        self.q_cmd = None
        self.coll_xml, self.coll_every, self.pc = coll_xml, coll_every, None
        self.pair_max = {}                 # pair index -> (depth m, key label, t) over the rollout, > 3 mm only
        self.floor_max = {}                # body -> (peak N, key label, t)

    def _setup(self, env):
        m, d = env.model, env.data
        self.env = env
        self.tb = env._torso_bid
        self.sole = (m.geom("L_sole").id, m.geom("R_sole").id)
        self.floor = m.geom("floor").id
        hg = _hand_geoms(m)
        self.hg = hg
        self.hand = set(hg.values())
        self.fore = {m.body(f"{s}_forearm").id: hg[s] for s in SIDES}
        self.feet = {m.body("L_foot").id: "L", m.body("R_foot").id: "R"}
        self.names = list(env._servo_names)
        na = env._nq_act
        self.act = [m.actuator(i).name for i in range(na)]          # A.run's q / ctrl order
        self.qadr = [int(m.jnt_qposadr[m.actuator_trnid[i, 0]]) for i in range(na)]
        for j in self.show:
            if j not in self.act:
                raise SystemExit(f"--show: no actuator {j}")
        self.rmax, self.rname = 0.0, ""
        self.f6 = np.zeros(6)
        sc = 0.5 * (d.geom_xpos[self.sole[0]] + d.geom_xpos[self.sole[1]])
        v = (d.xpos[self.tb] - sc)[:2]
        self.e_note = "sole centre -> torso origin at the start"
        if np.linalg.norm(v) < 0.05:                     # started upright: fall back to the torso heading
            v = d.xmat[self.tb].reshape(3, 3)[:2, 0].copy()
            self.e_note = "torso x heading at the start (torso was over the soles)"
        self.e = v / max(np.linalg.norm(v), 1e-9)
        if self.coll_xml:
            self.pc = ProxyCheck(self.coll_xml, m)
        self._reset_key()

    def _reset_key(self):
        self.kpeak = np.zeros(len(self.names))
        self.kover = np.zeros(len(self.names))
        self.kn = 0
        self.kcol = (0.0, -1, 0.0)         # deepest excess this key: (m, pair index, t)
        self.kfloor = {}                   # non-foot, non-hand floor contacts this key: body -> peak N

    def _collide(self, t):
        """per control step: the proxy check (every coll_every-th step) and the
        non-foot, non-hand floor contacts"""
        d = self.env.data
        if self.n % self.coll_every == 0:
            exc = self.pc(d)
            if len(exc):
                i = int(np.argmax(exc))
                if exc[i] > self.kcol[0]:
                    self.kcol = (float(exc[i]), i, t)
                for j in np.nonzero(exc > PEN_TOL)[0]:
                    if exc[j] > self.pair_max.get(int(j), (0.0,))[0]:
                        self.pair_max[int(j)] = (float(exc[j]), self.label, t)
        for b, f in self.contacts()["other"].items():
            self.kfloor[b] = max(self.kfloor.get(b, 0.0), f)
            if f > self.floor_max.get(b, (0.0,))[0]:
                self.floor_max[b] = (f, self.label, t)

    def collide_line(self):
        v, i, t = self.kcol
        s = (f"   collide: deepest {v*1e3:.1f}mm {self.pc.pair(i, v).split(' ', 1)[1]} at {t:.2f}s" if v >= 1e-4
             else "   collide: none (< 0.1 mm)")
        return s + " | floor (non-foot, non-hand) peak: " + (
            ", ".join(f"{b} {f:.1f}N" for b, f in sorted(self.kfloor.items(), key=lambda t: -t[1])) or "-")

    def collide_table(self):
        print(f"\n== self-penetration > {PEN_TOL*1e3:.0f} mm anywhere (proxy pairs, every {self.coll_every}th step):")
        if not self.pair_max:
            print("   none")
        for i, (v, lab, t) in sorted(self.pair_max.items(), key=lambda kv: -kv[1][0]):
            row = self.pc.pairs[i]
            print(f"   {v*1e3:6.1f}mm  {self.pc.pair(i, v).split(' ', 1)[1]:70s} key {lab!r} t {t:.2f}s"
                  f"{'  [adjacent: beyond the stop]' if row[4] >= 0 else ''}")
        print("== non-foot, non-hand floor contacts, peak normal force:")
        for b, (f, lab, t) in sorted(self.floor_max.items(), key=lambda kv: -kv[1][0]):
            print(f"   {b:12s} {f:6.1f}N  key {lab!r} t {t:.2f}s")
        if not self.floor_max:
            print("   none")

    def stall_line(self):
        if not self.kn:
            return "   stall: -"
        top = np.argsort(-self.kpeak)[:3]
        return "   stall: " + "  ".join(f"{self.names[i]} {self.kpeak[i]:.2f} ({self.kover[i]/self.kn:.0%} >0.8)"
                                         for i in top)

    def sample(self, label, key_end=False):
        env = self.env
        m, d = env.model, env.data
        R = d.xmat[self.tb].reshape(3, 3)
        up, front = float(R[2, 2]), float(R[2, 0])
        e = self.e
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
        pitch = tilt if float(R[:2, 2] @ e) >= 0.0 else -tilt
        sc = 0.5 * (d.geom_xpos[self.sole[0]] + d.geom_xpos[self.sole[1]])
        com_x = float((d.subtree_com[self.tb] - sc)[:2] @ e)
        hc = np.mean([d.geom_xpos[g] for g in self.hg.values()], axis=0)
        hand_x = float((hc - sc)[:2] @ e)
        flat = float(min(d.geom_xmat[g][8] for g in self.sole))
        cont = self.contacts()
        return self._row(label, key_end, up, front, pitch, com_x, hand_x, hc, flat, cont)

    def contacts(self):
        """floor contacts now: {feet|hands|other: {name: summed normal force N}}"""
        m, d = self.env.model, self.env.data
        cont = {"feet": {}, "hands": {}, "other": {}}
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor not in (c.geom1, c.geom2):
                continue
            g = c.geom2 if c.geom1 == self.floor else c.geom1
            mujoco.mj_contactForce(m, d, i, self.f6)
            b = int(m.geom_bodyid[g])
            hg = self.fore.get(b)
            if b in self.feet:
                k, n = "feet", self.feet[b]
            elif g in self.hand or (hg is not None and np.linalg.norm(c.pos - d.geom_xpos[hg]) < 0.03):
                # the forearm box reaches as far as the hand sphere: a contact within
                # 30 mm of the hand centre is the hand
                k, n = "hands", m.body(b).name[0]
            else:
                k, n = "other", m.body(b).name
            cont[k][n] = cont[k].get(n, 0.0) + float(self.f6[0])
        return cont

    def _row(self, label, key_end, up, front, pitch, com_x, hand_x, hc, flat, cont):
        env = self.env
        d = env.data
        na = len(self.act)
        deg = lambda v: round(math.degrees(float(v)), 2)    # noqa: E731
        q_cmd = {j: deg(self.q_cmd[i]) for i, j in enumerate(self.act)} if self.q_cmd is not None else {}
        ctrl = {j: deg(d.ctrl[i]) for i, j in enumerate(self.act)}     # the goal after clip + tick quantiser
        q_act = {j: deg(d.qpos[self.qadr[i]]) for i, j in enumerate(self.act)}
        row = dict(t=round(self.n * env.control_dt, 3), label=label, pelvis_z=float(d.qpos[2]), up=up, front=front,
                   pitch=pitch, com=com_x, hand=hand_x, hz=float(hc[2]), flat=flat, contacts=cont,
                   rmax=self.rmax, rjoint=self.rname, q_cmd=q_cmd, ctrl=ctrl, q=q_act, show=self.show)
        if key_end and self.kn:
            top = np.argsort(-self.kpeak)[:3]
            row["stall_top3"] = [(self.names[i], float(self.kpeak[i]), float(self.kover[i] / self.kn)) for i in top]
        assert na == len(ctrl)
        self.rows.append(row)
        self.rmax, self.rname = 0.0, ""
        return row

    @staticmethod
    def fmt(r):
        def grp(k):
            v = r["contacts"][k]
            return f"{','.join(sorted(v))} {sum(v.values()):5.1f}N" if v else "-"
        s = (f"{r['t']:6.2f}s {r['label'][:24]:24s} pz {r['pelvis_z']:.3f} up {r['up']:+.2f} fr {r['front']:+.2f} "
             f"pitch {r['pitch']:+4.0f} com {r['com']*1e3:+5.0f} hand {r['hand']*1e3:+5.0f} hz {r['hz']*1e3:4.0f}mm "
             f"flat {r['flat']:+.2f} | feet {grp('feet')} hands {grp('hands')} other {grp('other')} | "
             f"tau/stall {r['rmax']:.2f} {r['rjoint']}")
        for j in r.get("show", ()):
            s += f" | {j} cmd {r['q_cmd'].get(j, float('nan')):+.1f} goal {r['ctrl'][j]:+.1f} q {r['q'][j]:+.1f}"
        return s

    def _emit(self, label, key_end):
        print(self.fmt(self.sample(label, key_end)), flush=True)
        if key_end:
            if self.stall_report:
                print(self.stall_line(), flush=True)
            if self.pc is not None:
                print(self.collide_line(), flush=True)
            self._reset_key()

    def finish(self):
        """the last key's end (A.run returns without a label change)"""
        self._emit(self.label, True)
        if self.pc is not None:
            self.collide_table()

    def __call__(self, env, q, label):
        if self.env is None:
            self._setup(env)
            print(f"   sagittal axis e = ({self.e[0]:+.2f}, {self.e[1]:+.2f}): {self.e_note}", flush=True)
        tau = np.abs(np.asarray(env._servo_tau, float))
        stall = np.asarray(env._servo[2], float) * np.asarray(getattr(env, "_stall_prof", 1.0), float)
        r = tau / stall                    # the torque of the step just taken (the previous key's, at a boundary)
        if self.n:
            i = int(np.argmax(r))
            if r[i] > self.rmax:
                self.rmax, self.rname = float(r[i]), self.names[i]
            self.kpeak = np.maximum(self.kpeak, r)
            self.kover += r > 0.8
            self.kn += 1
            if self.pc is not None:
                self._collide(self.n * env.control_dt)
        t = self.n * env.control_dt
        if self.label is not None and label != self.label:
            self._emit(self.label, True)
            self.t_last = t
        elif self.every and t - self.t_last >= self.every - 1e-9:
            self._emit(label + " ~", False)
            self.t_last = t
        self.q_cmd = np.asarray(q, float)[:len(self.act)].copy()
        self.label = label
        self.n += 1


def named_sequence(name):
    """(start, seq) of A.sequences()[name] built on the current A.XML, planning
    only what the name needs"""
    if name == "supine":
        return "supine", A.seat_push()
    if name in ("supine_ik", "supine_ikc"):
        return "supine", A.seat_push_ik(A.rise_path(), centred=name.endswith("c"))
    if name in ("supine_ikh", "supine_ikf"):
        sfx = name[-1]
        dx_t, band = A.RISE_DX[sfx]
        arms = A.RISE_ARMS[sfx]
        return "supine", A.seat_push_ik(A.rise_path(arms=arms, dx_target=dx_t, margin=band), centred=True, arms=arms)
    return A.sequences()[name]


def load_keys(path):
    """a --keys file: a bare [[label, {offsets}, move_s, hold_s], ...] list, or
    an object carrying it under "keys" (the search output, getup_ref_fwd_roll.json)"""
    data = json.load(open(path))
    if isinstance(data, dict):
        if "keys" not in data:
            raise SystemExit(f"--keys {path}: a JSON object needs a \"keys\" list")
        data = data["keys"]
    seq = []
    for lab, off, mv, hd in data:
        o = {}
        for k, v in off.items():
            o.update(expand(k, float(v)) if k in MIRROR else {k: float(v)})
        seq.append((lab, o, float(mv), float(hd)))
    return seq


def prone_ok(r):
    """the roll's success: lying face down, flat (A.torso_axes front < -0.9, |up| < 0.25)"""
    return bool(r["front"] < -0.9 and abs(r["up"]) < 0.25)


def _roll(task):
    xml, seq, start, cond, goal = task
    install_plant(xml)
    r = A._one((seq, start, cond))
    ok = prone_ok(r) if goal == "prone" else r["stood"]
    return dict(ok=ok, stood=r["stood"], z=r["z"], up=r["up"], front=r["front"], trace=r["trace"])


def _on_track(trace, ref, dz=0.03, dup=0.2):
    last = None
    for t, rr in zip(trace, ref):
        if len(t) < 4 or abs(t[1] - rr[1]) > dz or abs(t[2] - rr[2]) > dup:
            break
        last = t
    return last


class Film:
    """A.run's per-control-step log that keeps every step's qpos and key label
    (then calls `inner`, the Tracer). Entry k is the state at k * control_dt
    from the sequence's first key (A.run logs before each env.step); finish()
    appends the state after the last step."""

    def __init__(self, inner=None):
        self.inner, self.env, self.qpos, self.label = inner, None, [], []

    def __call__(self, env, q, label):
        self.env = env
        self.qpos.append(env.data.qpos.copy())
        self.label.append(str(label))
        if self.inner is not None:
            self.inner(env, q, label)

    def finish(self):
        self.qpos.append(self.env.data.qpos.copy())
        self.label.append(self.label[-1] if self.label else "")


FILM_TILE = (480, 360)                      # w, h of one contact-sheet tile
# camera azimuth from the robot's final heading, deg; "track": from the body's own heading in
# every frame (render_film), so a roll about the long axis is seen from the side too
FILM_VIEWS = {"side": 90.0, "front34": 135.0, "track": 90.0}
FILM_DIST, FILM_ELEV, FILM_LOOK_Z = 1.15, -14.0, 0.22


def _font(size):
    from PIL import ImageFont
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def render_film(film, out, n=16, view="side", title=""):
    """ONE contact-sheet PNG of n frames evenly spaced in time over the rollout
    (the first and the final state included), each FILM_TILE with the time and
    the key label burnt in. Visual CAD meshes only (MuJoCo's default geom
    groups 0-2: the floor and the class "cad" meshes; the collision proxies are
    group 3/4 and hidden). The camera tracks the whole-body CoM in x/y at a fixed
    height FILM_LOOK_Z, FILM_DIST away, looking from the robot's side (azimuth
    heading + 90) or front three-quarter (heading + 135; heading = the torso's
    forward axis at the end of the rollout, when it stands). "track" re-aims
    every frame: heading = the torso's long (z) axis projected on the floor
    while it lies (|z_h| > 0.5), else its forward (x) axis -- the two agree
    through the forward get-up's pike and rise -- so the camera stays square to
    the body's side through a roll that yaws it."""
    from PIL import Image, ImageDraw
    env = film.env
    m, dt = env.model, float(env.control_dt)
    m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), FILM_TILE[0])
    m.vis.global_.offheight = max(int(m.vis.global_.offheight), FILM_TILE[1])
    # llvmpipe speckles the floor's horizon with shadow acne when the shadow
    # frustum (sized from the model extent) does not cover the floor (animate_v6, #80)
    m.stat.extent = max(float(m.stat.extent), 4.0)
    m.vis.quality.shadowsize = 8192
    d = mujoco.MjData(m)
    tb = env._torso_bid
    d.qpos[:] = film.qpos[-1]
    mujoco.mj_forward(m, d)
    R = d.xmat[tb].reshape(3, 3)
    fx, fy = R[0, 0], R[1, 0]
    if math.hypot(fx, fy) < 0.3:                 # not standing at the end: use the lateral axis
        fx, fy = R[1, 1], -R[0, 1]
    heading = math.degrees(math.atan2(fy, fx))
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.elevation = FILM_DIST, FILM_ELEV
    cam.azimuth = heading + FILM_VIEWS[view]
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[:3] = 1                      # floor (0) + CAD visual meshes (2); proxies (3, 4) off
    total = len(film.qpos) - 1
    idx = sorted({int(round(i * total / max(n - 1, 1))) for i in range(n)})
    cols = 4 if n <= 16 else 6
    rows = -(-len(idx) // cols)
    head_h = 34 if title else 0
    sheet = Image.new("RGB", (cols * FILM_TILE[0], rows * FILM_TILE[1] + head_h), (255, 255, 255))
    f_lab, f_head = _font(20), _font(18)
    if title:
        ImageDraw.Draw(sheet).text((8, 7), title, fill=(0, 0, 0), font=f_head)
    with mujoco.Renderer(m, FILM_TILE[1], FILM_TILE[0]) as r:
        for t_i, k in enumerate(idx):
            d.qpos[:] = film.qpos[k]
            mujoco.mj_forward(m, d)
            com = d.subtree_com[m.body_rootid[tb]]     # the whole robot's CoM (its free root body)
            cam.lookat[:] = [com[0], com[1], FILM_LOOK_Z]
            if view == "track":
                Rk = d.xmat[tb].reshape(3, 3)
                v = Rk[:2, 2] if math.hypot(*Rk[:2, 2]) > 0.5 else Rk[:2, 0]
                h = math.degrees(math.atan2(v[1], v[0])) + FILM_VIEWS[view]
                if t_i:                                  # unwrap against the previous frame
                    h = cam.azimuth + ((h - cam.azimuth + 180.0) % 360.0 - 180.0)
                cam.azimuth = h
            r.update_scene(d, camera=cam, scene_option=opt)
            img = Image.fromarray(r.render())
            dr = ImageDraw.Draw(img)
            txt = f"t {k * dt:5.1f} s  {film.label[k]}"
            bb = dr.textbbox((6, 4), txt, font=f_lab)
            dr.rectangle((bb[0] - 4, bb[1] - 3, bb[2] + 4, bb[3] + 3), fill=(255, 255, 255))
            dr.text((6, 4), txt, fill=(0, 0, 0), font=f_lab)
            sheet.paste(img, ((t_i % cols) * FILM_TILE[0], head_h + (t_i // cols) * FILM_TILE[1]))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    sheet.save(out)
    return out, [k * dt for k in idx]


def cmd_run(a):
    xml = resolve_xml(a.xml)
    install_plant(xml)
    over = parse_kv(a.cond)
    t0 = time.time()
    if a.keys:
        seq, start = load_keys(a.keys), a.start
    else:
        start_s, seq = named_sequence(a.seq)
        start = a.start or start_s
    start = start or "supine"
    s = plant_summary(xml)
    print(f"== run {a.keys or a.seq} from {start} on {xml}\n   mass {s['mass']:.3f} kg, shoulder z {s['shoulder_z']:.4f}, "
          f"reach {s['reach']:.4f}; {len(seq)} keys ({sum(k[2] + k[3] for k in seq):.1f} s), planned in "
          f"{time.time()-t0:.0f} s", flush=True)
    if _TC:
        from walker_env import tick_center_vector
        m = mujoco.MjModel.from_xml_path(xml)
        names = [m.actuator(i).name for i in range(m.nu)]
        native = dict(zip(names, np.degrees(tick_center_vector(names))))

        def _tc(j, c):
            n = native.get(j, 0.0)
            return f"{j} {c:g} +-180 (" + ("the env's native centre" if abs(n - c) < 0.05
                                            else f"overrides the env's {n:g}") + ")"
        print(f"   tick windows (sidecar {sidecar_path(xml)}): " + ", ".join(_tc(j, c) for j, c in _TC.items()))
    if a.conds == "nominal":
        cond = dict(A.NOMINAL, **over)
        print(f"   cond {cond}")
        tr = Tracer(a.every, a.stall_report, [s for s in (a.show or "").split(",") if s],
                    coll_xml=xml if a.collisions else None, coll_every=a.coll_every)
        film = Film(tr) if a.film else None
        r = A.run(seq, start, cond, log=film if film is not None else tr)
        tr.finish()
        if film is not None:
            film.finish()
            done = (('PRONE' if prone_ok(r) else 'not prone') if a.goal == "prone"
                    else ('STOOD' if r['stood'] else 'did not stand'))
            title = (f"{a.keys or a.seq} from {start}, {os.path.basename(xml)}, nominal, {a.film_view} view; "
                     f"{done} (up {r['up']:+.2f}, front {r['front']:+.2f}, pelvis z {r['z']:.3f})")
            path, ts = render_film(film, a.film, a.film_n, a.film_view, title)
            print(f"   film -> {path}: {len(ts)} frames at " + " ".join(f"{t:.1f}" for t in ts) + " s")
        if a.goal == "prone":
            print(f"=> {'PRONE' if prone_ok(r) else 'not prone'} (front < -0.9 and |up| < 0.25): pelvis z "
                  f"{r['z']:.3f}, up {r['up']:+.2f}, front {r['front']:+.2f}")
        else:
            print(f"=> {'STOOD' if r['stood'] else 'did not stand'}: pelvis z {r['z']:.3f}, up {r['up']:+.2f}, "
                  f"front {r['front']:+.2f}")
        if a.json:
            json.dump(dict(xml=xml, cond=cond, seq=[list(k) for k in seq], rows=tr.rows, result={k: v for k, v in r.items()
                           if k != "trace"}), open(a.json, "w"), indent=0)
        return
    if a.film:
        raise SystemExit("--film renders the nominal rollout: use it with --conds nominal")
    conds = [dict(c, **over) for c in (A.SEARCH_CONDS if a.conds == "search" else A.grid_conds())]
    ctx = mp.get_context("fork")
    with ctx.Pool(min(a.workers, len(conds))) as pool:
        res = pool.map(_roll, [(xml, seq, start, c, a.goal) for c in conds])
    ok = [r["ok"] for r in res]
    what = "prone (front < -0.9, |up| < 0.25)" if a.goal == "prone" else "stood"
    print(f"   {time.time()-t0:.0f} s. {what} {sum(ok)}/{len(ok)}")
    axes = A.GRID if a.conds == "grid" else {}
    for k, vals in axes.items():
        print(f"  {k:8s} " + "  ".join(f"{v}: {sum(o for o, c in zip(ok, conds) if c[k] == v)}/"
                                        f"{sum(1 for c in conds if c[k] == v)}" for v in vals))
    nom = next((r for r, c in zip(res, conds) if c == dict(A.NOMINAL, **over)), None)
    ref = nom if (nom and nom["ok"]) else next((r for r in res if r["ok"]), None)
    if nom:
        print(f"   nominal: {'OK' if nom['ok'] else 'FAILED'} ({what}), final pelvis z {nom['z']:.3f}, "
              f"up {nom['up']:+.2f}, front {nom['front']:+.2f}")
        print("   nominal trace: " + "  ".join(f"{t[0]}:{t[1]}" for t in nom["trace"]))
    fails = [(r, c) for r, c in zip(res, conds) if not r["ok"]]
    hist = {}
    for r, c in fails:
        if ref:
            last = _on_track(r["trace"], ref["trace"])
            key = last[0] if last else "(none)"
        else:
            last = max((t for t in r["trace"] if len(t) >= 4), key=lambda t: t[1], default=None)
            key = f"peak at {last[0]}" if last else "error"
        hist[key] = hist.get(key, 0) + 1
        if a.conds == "search" or len(fails) <= 24:
            d = {k: v for k, v in c.items() if v != A.NOMINAL.get(k)}
            print(f"   FAIL {d or 'nominal'}: final pz {r['z']:.3f} up {r['up']:+.2f} front {r['front']:+.2f}; "
                  + (f"last key on the reference track: {key} (pz {last[1]})" if ref and last else
                     f"{key} pz {last[1] if last else '?'}"))
    if fails:
        print("   failures by " + ("last key on track: " if ref else "peak key: ")
              + ", ".join(f"{k} x{v}" for k, v in sorted(hist.items(), key=lambda t: -t[1])))
    if a.json:
        json.dump([dict(cond=c, **r) for r, c in zip(res, conds)], open(a.json, "w"))


# =============================================================== search: supine -> prone roll
S2P_LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")
S2P_ARM = ("shoulder", "elbow")
S2P_START = ("lie supine (idle arms)", {"shoulder": 15.0, "elbow": 0.0}, 0.5, 0.8)
S2P_FINAL = ["flatten", {"hip_pitch": 0.0, "knee": 0.0, "ankle": 0.0, "shoulder": 90.0, "elbow": 0.0}, 1.5, 1.0]
PEN_FREE, PEN_FAIL, PEN_W = 0.005, 0.015, 5.0          # self-penetration: free / fail thresholds (m), weight


def s2p_space(P, nk, move=(0.4, 2.0), hold=(0.2, 1.0)):
    """per key, per side: 5 leg joints (A.RANGE, knee -130..5), shoulder (the
    XML range), elbow -100..10; move 0.4..2.0 s, hold 0.2..1.0 s (by default)"""
    names, bounds = [], []
    for k in range(nk):
        for s in SIDES:
            for j in S2P_LEG + S2P_ARM:
                n = f"{s}_{j}"
                b = ((-130.0, 5.0) if j == "knee" else tuple(float(v) for v in P.jrange[n]) if j == "shoulder"
                     else (-100.0, 10.0) if j == "elbow" else A.RANGE[n])
                names.append(f"k{k}_{n}"); bounds.append(b)
        names += [f"k{k}_t", f"k{k}_h"]; bounds += [tuple(move), tuple(hold)]
    return names, np.array(bounds, float)


def s2p_keys(x, nk, final=S2P_FINAL):
    """x {name: value} -> run --keys format (start key + nk searched + final)"""
    keys = [list(S2P_START)]
    for k in range(nk):
        off = {f"{s}_{j}": round(float(x[f"k{k}_{s}_{j}"]), 2) for s in SIDES for j in S2P_LEG + S2P_ARM}
        keys.append([f"roll k{k}", off, round(float(x[f"k{k}_t"]), 3), round(float(x[f"k{k}_h"]), 3)])
    keys.append(list(final))
    return keys


def s2p_seed(nk):
    """hand-made seed: roll over the LEFT shoulder. Sign conventions (getup_v6,
    v6_kin): hip_pitch - = flexion, knee - = flexion; hip_roll + on L / - on R =
    abduction, so R_hip_roll + swings the right leg across to the left; hip_yaw
    is the first hip joint (about the torso z), so with the hip flexed R_hip_yaw +
    turns the leg's +x toward +y, i.e. across to the left; shoulder + = backward
    (into the floor when supine), 180 = overhead along the torso."""
    base = dict(L_hip_yaw=0, L_hip_roll=0, L_hip_pitch=0, L_knee=0, L_ankle=0, L_shoulder=180, L_elbow=0,
                R_hip_yaw=0, R_hip_roll=0, R_hip_pitch=0, R_knee=0, R_ankle=0, R_shoulder=15, R_elbow=0)
    seq = [dict(base, R_hip_pitch=-60, R_knee=-60, R_elbow=-100, t=1.0, h=0.4),            # L arm overhead, R leg up
           dict(base, R_hip_pitch=-70, R_knee=-60, R_hip_yaw=35, R_hip_roll=30, R_shoulder=60, R_elbow=-100,
                t=1.0, h=0.4),                                                              # cross + elbow press
           dict(base, R_hip_pitch=-40, R_knee=-30, R_hip_yaw=35, R_hip_roll=30, R_shoulder=100, R_elbow=-100,
                t=0.8, h=0.4),                                                              # roll over
           dict(base, R_shoulder=90, t=1.0, h=0.5)]                                         # legs out, prone
    seq = (seq + [seq[-1]] * nk)[:nk] if nk >= len(seq) else seq[:nk]
    x = {}
    for k, kk in enumerate(seq):
        for n, v in kk.items():
            x[f"k{k}_{n}" if n not in ("t", "h") else f"k{k}_{n}"] = float(v)
    return x


def s2p_mirror(x):
    """the same roll over the other shoulder: swap sides, negate yaw / roll"""
    out = {}
    for n, v in x.items():
        k, rest = n.split("_", 1)
        if rest[:2] in ("L_", "R_"):
            s, j = rest[0], rest[2:]
            out[f"{k}_{'R' if s == 'L' else 'L'}_{j}"] = -v if j in ("hip_yaw", "hip_roll") else v
        else:
            out[n] = v
    return out


def _s2p_eval(task):
    """one rollout: score (higher better), success, and the pieces"""
    xml, keys, cond, pen_every = task
    install_plant(xml)
    st = dict(n=0, pen=0.0, pair="")

    def log(env, q, label):
        st["env"] = env
        if st["n"] % pen_every == 0:
            if "pc" not in st:
                st["pc"] = ProxyCheck(xml, env.model, skip_physics=True)
            exc = st["pc"](env.data)
            i = int(np.argmax(exc)) if len(exc) else -1
            if i >= 0 and exc[i] > st["pen"]:
                st["pen"], st["pair"] = float(exc[i]), st["pc"].pair(i, float(exc[i]))
        st["n"] += 1
    try:
        r = A.run([tuple(k) for k in keys], "supine", cond, log=log)
    except Exception as e:                     # an unstable rollout scores as a failure
        return dict(score=-10.0, success=False, front=1.0, up=0.0, speed=1.0, pen=0.0, pair=repr(e))
    qv = np.abs(st["env"].data.qvel[:6]).max()       # the free joint: body still?
    speed = min(1.0, float(qv))
    score = (-r["front"] - 0.5 * abs(r["up"]) - 0.2 * speed
             - PEN_W * 100.0 * max(0.0, st["pen"] - PEN_FREE))
    ok = bool(r["front"] < -0.9 and abs(r["up"]) < 0.25 and st["pen"] <= PEN_FAIL)
    return dict(score=float(score), success=ok, front=float(r["front"]), up=float(r["up"]), speed=speed,
                pen=st["pen"], pair=st["pair"])


# --score protect: the roll scored on the STS protection and the landing, from the same rollout.
# The plant, servo set, envelope and load model are sim/getup_ref_overload.py's (the meas plant,
# STS3250 hip rolls, kp as built; sts_servo_model.STSProtection with the cutoff ENFORCED on the
# torque reading, so a tripped servo goes limp mid-rollout), the lead currents
# sim/current_budget.py's (lower = "bridge" model, per power-lite branch J4-J7).
PROT_LOAD, PROT_HARD_S = 0.80, 1.0       # load threshold; longest continuous time above it allowed
LEAD_A, LEAD_HARD_S = 3.0, 1.0           # a lead's limit on the lower current model; time allowed above it
IMPACT_N = 40.0                          # torso floor force (N) the landing should stay below
PROT_PEN_FREE, PROT_PEN_FAIL = 0.002, 0.003  # protect score: the proxy audit's 3 mm limit (free below 2 mm)
HEAD_N = 8.0                             # head floor force (N) free of penalty in the roll
ARM_ERR_DEG, ARM_ERR_S = 40.0, 0.5       # shoulder |commanded - actual| that marks a trapped arm, for this long
SOLE_HIGH_M = 0.25                       # a sole higher than this above the floor: a leg flung up
LEADS = ("J4 R leg", "J5 R upper", "J6 L leg", "J7 L upper")


def _cont_max(mask, dt):
    """longest run of True along axis 0, seconds, per column"""
    run = np.zeros(mask.shape[1:]); best = np.zeros(mask.shape[1:])
    for row in mask:
        run = np.where(row, run + dt, 0.0)
        best = np.maximum(best, run)
    return best


def _s2p_eval_protect(task):
    """one roll rollout on getup_ref_overload's plant under `cond` (+ "protect": score the
    protection terms, enforce the cutoff) -> score (higher better), success, and the pieces"""
    keys, cond, envelope, pen_every = task
    import getup_ref_overload as O
    import sts_servo_model as SM
    import current_budget as CB
    protect = cond.get("protect", True)
    design = cond.get("plant") == "design"
    cond = {k: v for k, v in cond.items() if k not in ("protect", "plant")}
    st = dict(n=0, pen=0.0, pair="", tau=[], qd=[], torso=0.0, head=0.0, arm=0.0, sole_z=0.0, err_run=0.0,
              err_max=0.0)
    if design:                                 # the design plant and A's servo set (verify's grid)
        install_plant(NEW_XML)
        dmk = A.make_env

    def mk(c):
        if design:
            env, p = dmk(c)
            st.update(names=[env.model.actuator(i).name for i in range(env._nq_act)], volts=11.1)
            return env, p
        env, p, names, volts = O.make_env(c, envelope)
        st.update(names=names, volts=volts)
        return env, p
    saved = A.make_env
    A.make_env = mk

    def log(env, q, label):
        m, d, dt = env.model, env.data, env.control_dt
        if "prot" not in st:
            st["env"] = env
            st["prot"] = SM.STSProtection(env, st["names"], enforce=protect, load="torque",
                                          overcurrent_a=SM.OVERCURRENT_A_DS if protect else None, volts=st["volts"])
            # on the design plant every proxy pair, exactly as run --collisions' audit (the leg-vs-leg
            # pairs the physics also collides included: a crossed leg's thighs read there)
            st["pc"] = ProxyCheck(NEW_XML, m) if design else ProxyCheck(O.XML, m, skip_physics=True)
            st["floor"] = m.geom("floor").id
            st["sole"] = (m.geom("L_sole").id, m.geom("R_sole").id)
            st["tb"], st["hb"] = m.body("torso").id, m.body("head").id
            st["arms"] = {m.body(n).id for n in ("L_arm", "L_forearm", "R_arm", "R_forearm")}
            st["sh"] = [(st["names"].index(j), int(m.jnt_qposadr[m.joint(j).id])) for j in ("L_shoulder", "R_shoulder")]
        else:
            st["prot"].tick(env, dt)
            na = len(st["names"])
            st["tau"].append(np.array(env._servo_tau[:na], dtype=float))
            st["qd"].append(np.array(d.qvel[env._jqvel][:na], dtype=float))
        f6 = np.zeros(6)
        per = {}
        for i in range(d.ncon):
            c = d.contact[i]
            if st["floor"] not in (c.geom1, c.geom2):
                continue
            g = c.geom2 if c.geom1 == st["floor"] else c.geom1
            mujoco.mj_contactForce(m, d, i, f6)
            b = int(m.geom_bodyid[g])
            per[b] = per.get(b, 0.0) + f6[0]
        st["torso"] = max(st["torso"], per.get(st["tb"], 0.0))
        st["head"] = max(st["head"], per.get(st["hb"], 0.0))
        st["arm"] = max(st["arm"], sum(v for b, v in per.items() if b in st["arms"]))
        st["sole_z"] = max(st["sole_z"], max(float(d.geom_xpos[g][2]) for g in st["sole"]))
        err = max(abs(float(q[i]) - float(d.qpos[a])) for i, a in st["sh"])
        st["err_run"] = st["err_run"] + dt if err > math.radians(ARM_ERR_DEG) else 0.0
        st["err_max"] = max(st["err_max"], st["err_run"])
        if st["n"] % pen_every == 0:
            exc = st["pc"](d)
            i = int(np.argmax(exc)) if len(exc) else -1
            if i >= 0 and exc[i] > st["pen"]:
                st["pen"], st["pair"] = float(exc[i]), st["pc"].pair(i, float(exc[i]))
        st["n"] += 1
    try:
        r = A.run([tuple(k) for k in keys], "supine", cond, log=log)
        env = st["env"]
        st["prot"].tick(env, env.control_dt)
    except Exception as e:                     # an unstable rollout scores as a failure
        return dict(score=-20.0, success=False, prone=False, front=1.0, up=0.0, speed=1.0, pen=0.0, pair=repr(e),
                    cont80=9.9, over80=9.9, trips=["error"], lead=9.9, lead_name="", torso=0.0, head=0.0, arm=0.0,
                    sole_z=0.0, arm_err=9.9, protect=protect)
    finally:
        A.make_env = saved
    dt = env.control_dt
    names = st["names"]
    stall = np.asarray(st["prot"].stall0, float)
    tau, qd = np.array(st["tau"]), np.array(st["qd"])
    ld = np.abs(tau) / stall
    cont = _cont_max(ld > PROT_LOAD, dt)
    j80 = int(np.argmax(cont))
    over80 = float((np.clip(ld - PROT_LOAD, 0.0, None)).sum() * dt)
    rep = st["prot"].report()
    trips = [f"{n} @ {v['trip_t']}" for n, v in rep.items() if v["trip_t"] is not None]
    trips += [f"{n} oc @ {v['oc_trip_t']}" for n, v in rep.items() if v["oc_trip_t"] is not None]
    br = CB.branch_amps(names, CB.servo_amps(names, tau, qd, np.asarray(st["prot"].w0, float), st["volts"], "bridge"))
    lc = {b: float(_cont_max((br[b] > LEAD_A)[:, None], dt)[0]) for b in LEADS}
    lead_name = max(lc, key=lc.get)
    qv = np.abs(env.data.qvel[:6]).max()
    speed = min(1.0, float(qv))
    prone = bool(r["front"] < -0.9 and abs(r["up"]) < 0.25)
    score = (-r["front"] - 0.5 * abs(r["up"]) - 0.2 * speed
             - PEN_W * 100.0 * max(0.0, st["pen"] - PROT_PEN_FREE)
             - 0.04 * max(0.0, st["torso"] - 30.0)
             - 0.1 * max(0.0, st["head"] - HEAD_N)          # the camera head is not a landing pad
             - 8.0 * max(0.0, st["sole_z"] - SOLE_HIGH_M))
    if protect:
        score -= (2.0 * max(0.0, float(cont[j80]) - 0.5) + 10.0 * max(0.0, float(cont[j80]) - PROT_HARD_S)
                  + 0.5 * over80 + 5.0 * bool(trips)
                  + 1.0 * max(0.0, lc[lead_name] - 0.5) + 5.0 * max(0.0, lc[lead_name] - LEAD_HARD_S)
                  + 2.0 * max(0.0, st["err_max"] - ARM_ERR_S) + 0.05 * max(0.0, st["arm"] - 10.0))
    ok = prone and st["pen"] <= PROT_PEN_FAIL and (not protect or (
        not trips and cont[j80] <= PROT_HARD_S and lc[lead_name] <= LEAD_HARD_S))
    return dict(score=float(score), success=bool(ok), prone=prone, front=float(r["front"]), up=float(r["up"]),
                speed=speed, pen=st["pen"], pair=st["pair"], cont80=float(cont[j80]), cont80_joint=names[j80],
                over80=over80, trips=trips, lead=lc[lead_name], lead_name=lead_name, torso=st["torso"],
                head=st["head"], arm=st["arm"], sole_z=st["sole_z"], arm_err=st["err_max"], protect=protect)


def protect_conds():
    """the overload study's seven full-strength conditions on its plant (protection scored,
    cutoff enforced), plus four corners of verify's robustness grid on the design plant
    (outcome, landing and self-penetration only)"""
    full = [dict(c, tilt=0.0) for _, c in __import__("getup_ref_overload").CONDS if c["stall_k"] == 1.0]
    g = dict(protect=False, plant="design")
    extra = [dict(A.NOMINAL, **g),                   # the nominal of run --collisions' proxy audit
dict(A.NOMINAL, tilt=10.0, stall_k=0.85, mass_k=1.1, fric=0.5, mu=1.0, play=4.0, **g),
             dict(A.NOMINAL, tilt=-10.0, stall_k=0.85, mass_k=1.1, fric=0.05, mu=0.5, play=1.0, **g),
             dict(A.NOMINAL, tilt=10.0, fric=0.05, mu=0.5, play=1.0, **g),
             dict(A.NOMINAL, tilt=-10.0, fric=0.5, mu=1.0, play=4.0, **g)]
    return full + extra


def s2p_strategies(nk):
    """hand-made seeds for --score protect, each a roll over the LEFT side (mirror for the right).
    Sign conventions: see s2p_seed. Supine, shoulder + presses the arm into the floor (the
    sagittal arm cannot rise past -20 toward the ceiling), so an arm only gets overhead by
    pushing the body up -- the old winner's stall. These keep the under-side (left) arm still
    along the body (no commanded motion against the body's weight) and roll with the legs."""
    z = dict(L_hip_yaw=0, L_hip_roll=0, L_hip_pitch=0, L_knee=0, L_ankle=0, L_shoulder=10, L_elbow=0,
             R_hip_yaw=0, R_hip_roll=0, R_hip_pitch=0, R_knee=0, R_ankle=0, R_shoulder=10, R_elbow=0)
    legs = [dict(z, R_hip_pitch=-70, R_knee=-70, L_hip_pitch=-15, L_knee=-15, t=1.5, h=0.4),      # top leg up
            dict(z, R_hip_pitch=-75, R_knee=-60, R_hip_yaw=35, R_hip_roll=30, L_hip_pitch=-15, L_knee=-15,
                 t=1.8, h=0.6),                                                                     # across
            dict(z, R_hip_pitch=-35, R_knee=-35, R_hip_yaw=30, R_hip_roll=25, t=1.8, h=0.6),     # pelvis leads
            dict(z, L_shoulder=10, R_shoulder=10, t=2.0, h=0.6)]                                  # legs out, prone
    swing = [dict(k) for k in legs]                 # (3) the top arm swings forward/overhead once on the side
    swing[1].update(R_shoulder=45, R_elbow=-60)      # a short press to start the roll
    swing[2].update(R_shoulder=150, R_elbow=-30)
    swing[3].update(R_shoulder=180, R_elbow=0)
    fold = [dict(k) for k in legs]                   # (4) the under-side forearm folded until prone-ish
    for k in fold[:3]:
        k.update(L_elbow=-100, L_shoulder=0)
    fold[3].update(L_elbow=0, L_shoulder=10)
    # (5) the top-side elbow press: the right forearm folded up (elbow -100), the shoulder then
    # presses the ELBOW into the floor -- a 160 mm lever instead of the straight arm's 320, so
    # lifting the right side costs about half the torque -- while the right leg crosses over;
    # once on the side the right arm swings over the top, the left (under) arm never moves
    press = [dict(z, R_elbow=-100, R_hip_pitch=-60, R_knee=-70, t=1.2, h=0.3),
             dict(z, R_elbow=-100, R_shoulder=60, R_hip_pitch=-75, R_knee=-60, R_hip_yaw=35, R_hip_roll=30,
                  t=1.2, h=0.4),
             dict(z, R_elbow=-100, R_shoulder=110, R_hip_pitch=-40, R_knee=-40, R_hip_yaw=30, R_hip_roll=25,
                  t=1.2, h=0.5),
             dict(z, R_shoulder=120, t=1.8, h=0.6)]
    out = {}
    for tag, seq in (("legs", legs), ("swing", swing), ("fold", fold), ("press", press)):
        seq = (seq + [seq[-1]] * nk)[:nk]
        out[tag] = {f"k{k}_{n}": float(v) for k, kk in enumerate(seq) for n, v in kk.items()}
    old = json.load(open(A.FWD_ROLL_JSON))["keys"] if os.path.exists(A.FWD_ROLL_JSON) else None
    if old and len(old) - 2 == nk:                  # the old winner (same key count)
        out["old"] = {}
        for k, (_, off, t, h) in enumerate(old[1:-1]):
            out["old"].update({f"k{k}_{n}": float(v) for n, v in off.items()})
            out["old"].update({f"k{k}_t": float(t), f"k{k}_h": float(h)})
        # (6) the old winner with its pressing (left) arm's elbow folded: the press moves to the
        # elbow, half the straight arm's lever -- the stall's direct cause removed
        out["oldfold"] = dict(out["old"], k0_L_elbow=-100.0, k1_L_elbow=-100.0, k2_L_elbow=-50.0)
    return out


def cmd_search(a):
    xml = resolve_xml(a.xml)
    install_plant(xml)
    P = Plant(xml)
    final = json.loads(a.final_key) if a.final_key else S2P_FINAL
    names, bounds = s2p_space(P, a.nk, move=(0.4, a.move_max), hold=(0.2, a.hold_max))
    lo, hi = bounds[:, 0], bounds[:, 1]
    protect = a.score == "protect"
    if protect:
        base = s2p_strategies(a.nk)
        base["seed"] = s2p_seed(a.nk)
    else:
        base = {"seed": s2p_seed(a.nk)}
    seeds = dict(base)
    for tag, x in base.items():
        seeds[f"{tag}_mirror"] = s2p_mirror(x)
    if "seed_mirror" in seeds:
        seeds["mirror"] = seeds["seed_mirror"]       # the old name
    if a.seed_out:
        for tag, x in seeds.items():
            p = f"{a.seed_out}_{tag}.json"
            json.dump(s2p_keys(x, a.nk, final), open(p, "w"), indent=1)
            print(p)
        return
    if a.seeds:
        order = [None if s == "random" else s for s in a.seeds.split(",")]
        for s in order:                                # a previous search's output: refine from its best
            if s is not None and s.endswith(".json") and os.path.exists(s):
                d = json.load(open(s))
                if d.get("nk") != a.nk or "x" not in d:
                    raise SystemExit(f"--seeds {s}: not an nk {a.nk} search output")
                seeds[s] = dict(zip(d["names"], d["x"]))
        for s in order:
            if s is not None and s not in seeds:
                raise SystemExit(f"--seeds: no seed {s!r} (have {', '.join(seeds)}, random)")
    else:
        order = ["seed", None, "mirror", None]
    if protect:
        conds = protect_conds()
        evalf, mk_task = _s2p_eval_protect, (lambda ks, c: (ks, c, a.envelope, a.pen_every))
        what = (f"score = -front - 0.5|up| - 0.2 speed - self-pen (free {PROT_PEN_FREE*1e3:g} mm, fail "
                f"{PROT_PEN_FAIL*1e3:g} mm) - 0.04 (torso impact - 30 N) - 0.1 (head force - {HEAD_N:g} N) - 8 (sole z - "
                f"{SOLE_HIGH_M} m); on the 'protect' conds also - 2 (longest >{PROT_LOAD:.0%} - 0.5 s) - 10 (... - "
                f"{PROT_HARD_S} s) - 0.5 integral(load - {PROT_LOAD}) - 5 [any trip] - lead >{LEAD_A:g} A (1 / 5 "
                f"past 0.5 / {LEAD_HARD_S} s) - 2 (shoulder error >{ARM_ERR_DEG:g} deg time - {ARM_ERR_S} s) - "
                f"0.05 (arm floor force - 10 N); getup_ref_overload's plant and servos, envelope {a.envelope}, "
                f"cutoff ENFORCED (torque reading + over-current)")
    else:
        conds = A.SEARCH_CONDS
        evalf, mk_task = _s2p_eval, (lambda ks, c: (xml, ks, c, a.pen_every))
        what = (f"score = -front - 0.5|up| - 0.2 min(1, max|root qvel|) - {PEN_W:g}*100*max(0, self-pen - "
                f"{PEN_FREE*1e3:g} mm); success = front < -0.9, |up| < 0.25, self-pen <= {PEN_FAIL*1e3:g} mm")
    print(f"== search supine -> prone on {O_XML_NOTE if protect else xml}: nk {a.nk}, {len(names)} variables, pop "
          f"{a.pop}, elite {a.elite}, {a.restarts} restarts x {a.iters} iters (seeds {order}), {len(conds)} conds "
          f"(fitness = worst), workers {a.workers}, budget {a.budget_min:g} min\n   {what}; final key {final}",
          flush=True)
    t0 = time.time()
    best = dict(fit=-np.inf)
    ctx = mp.get_context("fork")
    with ctx.Pool(a.workers) as pool:
        for r in range(a.restarts):
            rng = np.random.default_rng(a.seed + r)
            kind = order[r % len(order)]
            mu = np.clip(np.array([seeds[kind][n] for n in names]), lo, hi) if kind else rng.uniform(lo, hi)
            sd = (hi - lo) * (a.seed_sd if kind else 0.35)
            rbest, stale = -np.inf, 0
            for it in range(a.iters):
                if time.time() - t0 > a.budget_min * 60:
                    print(f"   budget of {a.budget_min:g} min reached", flush=True)
                    break
                X = np.clip(mu + sd * rng.standard_normal((a.pop, len(names))), lo, hi)
                X[0] = mu
                keysets = [s2p_keys(dict(zip(names, x)), a.nk, final) for x in X]
                tasks = [mk_task(ks, c) for ks in keysets for c in conds]
                res = pool.map(evalf, tasks, chunksize=2)
                res = [res[i * len(conds):(i + 1) * len(conds)] for i in range(a.pop)]
                fit = np.array([min(rr["score"] for rr in rs) for rs in res])
                succ = [sum(rr["success"] for rr in rs) for rs in res]
                ib = int(fit.argmax())
                el = X[np.argsort(fit)[-a.elite:]]
                mu, sd = el.mean(0), 0.7 * sd + 0.3 * el.std(0)
                if fit[ib] > best["fit"]:
                    best = dict(fit=float(fit[ib]), x=X[ib].copy(), keys=keysets[ib], per_cond=res[ib], succ=succ[ib],
                                restart=r, iter=it)
                    json.dump(dict(x=[float(v) for v in best["x"]], names=names, keys=best["keys"], score=best["fit"],
                                   successes=best["succ"], per_cond=[dict(cond=c, **rr) for c, rr in zip(conds, res[ib])],
                                   xml=xml, nk=a.nk, restart=r, iter=it, seed=kind or "random", score_kind=a.score,
                                   envelope=a.envelope if protect else None), open(a.out, "w"), indent=1)
                if fit[ib] > rbest + 1e-3:
                    rbest, stale = float(fit[ib]), 0
                else:
                    stale += 1
                print(f"restart {r} ({kind or 'random'}) iter {it:2d}: best {fit[ib]:+.3f} ({succ[ib]}/{len(conds)}) "
                      f"mean {fit.mean():+.3f} | overall {best['fit']:+.3f} ({best['succ']}/{len(conds)}) "
                      f"{(time.time()-t0)/60:.1f} min", flush=True)
                if best["succ"] == len(conds) and succ[ib] == len(conds) and stale >= a.patience:
                    print(f"   restart {r}: {len(conds)}/{len(conds)} and no gain for {a.patience} iters, next restart",
                          flush=True)
                    break
            if time.time() - t0 > a.budget_min * 60:
                break
    print(f"=> best {best['fit']:+.3f} ({best['succ']}/{len(conds)}) from restart {best['restart']} iter "
          f"{best['iter']} -> {a.out}")
    for c, rr in zip(conds, best["per_cond"]):
        print("   " + _cond_line(c, rr))


O_XML_NOTE = "build/v6/sim/bimo_biped_v6ar_meas.xml (getup_ref_overload's plant)"


def _cond_line(c, rr):
    d = {k: v for k, v in c.items() if v != A.NOMINAL.get(k)}
    s = (f"{str(d or 'nominal'):44s} score {rr['score']:+.3f} {'OK  ' if rr['success'] else 'FAIL'} front "
         f"{rr['front']:+.2f} up {rr['up']:+.2f} speed {rr['speed']:.2f} self-pen {rr['pen']*1e3:.1f}mm")
    if "cont80" in rr:
        s += (f" | >80% {rr['cont80']:.2f}s ({rr.get('cont80_joint', '')}) int {rr['over80']:.2f} trips "
              f"{rr['trips'] or '-'} lead {rr['lead']:.2f}s ({rr['lead_name']}) torso {rr['torso']:.1f}N head "
              f"{rr['head']:.1f}N arm {rr['arm']:.1f}N sole z {rr['sole_z']:.2f}m arm-err {rr['arm_err']:.2f}s")
    return s + (f" {rr['pair']}" if rr["pair"] else "")


# =============================================================== main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    v = sub.add_parser("variant", help="write a hybrid plant (study_TAG.xml next to the base)")
    v.add_argument("--base", default="new", help="new | old | path to a built plant")
    v.add_argument("--shoulder-dz", type=float, default=0.0, help="mm, + = up")
    v.add_argument("--fore-dl", type=float, default=0.0, help="mm longer forearm")
    v.add_argument("--upper-dl", type=float, default=0.0, help="mm longer upper arm")
    v.add_argument("--range", action="append", help="JOINT_OR_ROLE=lo,hi deg (jnt_range + ctrlrange); repeatable")
    v.add_argument("--tick-center", action="append",
                   help="JOINT_OR_ROLE=deg: a re-zeroed servo horn -- `run` centres that servo's 0..4095 tick "
                        "window (goals and readback) on deg, i.e. deg +-180, instead of 0 +-180; repeatable; "
                        "recorded in the sidecar study_TAG.json")
    v.add_argument("--tag", required=True)
    h = sub.add_parser("handover", help="static hands-to-feet handover map")
    h.add_argument("--xml", default="new")
    h.add_argument("--step", type=float, default=5.0)
    h.add_argument("--margin", type=float, default=0.020, help="m, |CoM x - cx| allowed")
    h.add_argument("--cx", type=float, default=0.0, help="m, CoM target from the sole centre")
    h.add_argument("--touch", type=float, default=0.0, help="m, hand lowest point at or below this touches")
    h.add_argument("--sink", type=float, default=0.030,
                   help="m, deepest hand-below-floor still counted (a nearby arm angle puts it on the floor; "
                        "the 5 deg arm grid moves the hand ~28 mm)")
    h.add_argument("--range", action="append", help="ROLE=lo,hi grid bounds (hip_pitch knee ankle shoulder elbow)")
    h.add_argument("--fix", action="append", help="ROLE=deg mirrored hold (hip_roll hip_yaw ankle_roll)")
    h.add_argument("--report-collisions", action="store_true",
                   help="list self-penetrating candidates (collision-free first) instead of rejecting them")
    h.add_argument("--top", type=int, default=15)
    h.add_argument("--workers", type=int, default=12)
    h.add_argument("--json", default=None)
    p = sub.add_parser("pose", help="vet one arbitrary pose")
    p.add_argument("--xml", default="new")
    p.add_argument("--set", action="append", help="JOINT_OR_ROLE=deg (roll/yaw roles mirrored); repeatable")
    p.add_argument("--min-mm", type=float, default=0.5, help="list pairs penetrating more than this")
    p.add_argument("--no-cad", action="store_true")
    r = sub.add_parser("run", help="roll out a keyframe sequence with a rich trace")
    r.add_argument("--xml", default="new")
    r.add_argument("--start", default=None, choices=("supine", "prone"))
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument("--keys", help="JSON [[label, {offsets}, move_s, hold_s], ...]")
    g.add_argument("--seq", help="a name from A.sequences(), planned on --xml")
    r.add_argument("--cond", action="append", help="k=v over A.NOMINAL (fric mu play stall_k mass_k tilt)")
    r.add_argument("--conds", default="nominal", choices=("nominal", "search", "grid"))
    r.add_argument("--workers", type=int, default=12)
    r.add_argument("--every", type=float, default=None, help="also print every S seconds")
    r.add_argument("--goal", default="stand", choices=("stand", "prone"),
                   help="what counts as success: standing (A.run's stood) or the roll's prone criterion")
    r.add_argument("--collisions", action="store_true",
                   help="proxy self-penetration along the rollout + non-foot/non-hand floor contacts per key, "
                        "and a table of every pair beyond 3 mm")
    r.add_argument("--coll-every", type=int, default=5, help="control steps between proxy checks")
    r.add_argument("--stall-report", action="store_true",
                   help="per key: the top-3 joints by peak |torque|/stall and the time fraction above 0.8")
    r.add_argument("--show", default=None,
                   help="J1,J2,...: print commanded target, goal after clip+quantiser (data.ctrl) and actual angle")
    r.add_argument("--json", default=None)
    r.add_argument("--film", default=None, metavar="OUT.png",
                   help="nominal only: render the rollout off-screen (CPU, Mesa llvmpipe) to ONE contact-sheet "
                        "PNG of --film-n frames evenly spaced in time, time and key label burnt in")
    r.add_argument("--film-n", type=int, default=16)
    r.add_argument("--film-view", default="side", choices=tuple(FILM_VIEWS))
    sr = sub.add_parser("search", help="CEM keyframe search for a supine -> prone roll")
    sr.add_argument("--xml", default="new")
    sr.add_argument("--nk", type=int, default=4)
    sr.add_argument("--restarts", type=int, default=4)
    sr.add_argument("--iters", type=int, default=30)
    sr.add_argument("--pop", type=int, default=64)
    sr.add_argument("--elite", type=int, default=10)
    sr.add_argument("--workers", type=int, default=12)
    sr.add_argument("--seed", type=int, default=0)
    sr.add_argument("--pen-every", type=int, default=10, help="control steps between self-penetration checks")
    sr.add_argument("--patience", type=int, default=8,
                    help="end a restart once its best is 7/7 and has not improved for this many iters")
    sr.add_argument("--budget-min", type=float, default=40.0, help="stop (keeping the best) after this many minutes")
    sr.add_argument("--final-key", default=None, help='JSON ["label", {offsets}, move_s, hold_s]')
    sr.add_argument("--seed-out", default=None, help="write PREFIX_seed.json / PREFIX_mirror.json (run --keys) and exit")
    sr.add_argument("--out", default="roll_s2p.json")
    sr.add_argument("--score", default="prone", choices=("prone", "protect"),
                    help="prone: the roll's outcome on --xml (the 2026-12-18 search); protect: also the STS "
                         "protection (enforced), lead currents, landing impact and trapped arms, on "
                         "getup_ref_overload's plant and servo set (--xml is then only the plant the seeds' "
                         "ranges come from)")
    sr.add_argument("--envelope", default="11.1V", help="--score protect: getup_ref_overload.ENVELOPES key")
    sr.add_argument("--seeds", default=None,
                    help="comma list of restart seeds in order (cycled): seed, mirror, legs, swing, fold, press, "
                         "old, oldfold and <tag>_mirror for each, random, or a previous search's --out JSON "
                         "(same --nk) to refine its best")
    sr.add_argument("--seed-sd", type=float, default=0.15,
                    help="a seeded restart's initial spread, as a fraction of each variable's range")
    sr.add_argument("--move-max", type=float, default=2.0, help="s, a key's longest move")
    sr.add_argument("--hold-max", type=float, default=1.0, help="s, a key's longest hold")
    a = ap.parse_args(argv)
    {"variant": cmd_variant, "handover": cmd_handover, "pose": cmd_pose, "run": cmd_run,
     "search": cmd_search}[a.cmd](a)


if __name__ == "__main__":
    main()
