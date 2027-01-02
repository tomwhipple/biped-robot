"""robo/robot.json, the biped's description for robo-control, is generated (tools/gen_robot_json.py)
from the repository's sources of truth; this fails when the committed file is stale, holds
bipedd's own channel table (pi/bipedd/src/link_rules.cpp) to it, and holds its segment lengths
(`geometry`) to the plant as MuJoCo compiles it."""
import json
import os
import re
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import gen_robot_json  # noqa: E402


def test_committed_description_is_current():
    with open(gen_robot_json.OUT) as f:
        committed = f.read()
    assert committed == gen_robot_json.render(), "robo/robot.json is stale: run tools/gen_robot_json.py"


def test_bipedd_has_the_same_channels_in_the_same_order():
    src = open(os.path.join(ROOT, "pi", "bipedd", "src", "link_rules.cpp")).read()
    table = re.search(r"const Channel kChannels\[kNumChannels\] = \{(.*?)\n\};", src, re.S).group(1)
    rows = re.findall(r'\{"(\w+)",[^}]*?,\s*(-?[\d.]+)f,\s*(true|false)\}', table)
    desc = json.loads(gen_robot_json.render())
    assert [(n, float(d), h == "true") for n, d, h in rows] == \
        [(c["name"], c["default"], c["hold"]) for c in desc["intent_channels"]]
    assert set(desc["home"]) == {c["name"] for c in desc["intent_channels"] if c["hold"]}


def test_joints_and_limits_come_from_the_firmware():
    desc = json.loads(gen_robot_json.render())
    mech = gen_robot_json.mech_envelope()
    assert [a["name"] for a in desc["actuators"]] == list(mech)
    for a in desc["actuators"]:
        lo, hi = mech[a["name"]]
        assert a["min"] < a["max"] and abs(a["min"] - lo * 3.141592653589793 / 180) < 1e-4
        assert abs(a["max"] - hi * 3.141592653589793 / 180) < 1e-4
    warn, land = gen_robot_json.guard_levels()
    assert (warn, land) == (10.5, 9.9)
    pack = next(s for s in desc["sensors"] if s["name"] == "pack")
    assert pack["warn_below"] == warn and desc["power"]["min_v"] == land


# ---- geometry: the segment lengths of the console's figure (robo-control docs/interfaces.md section 3)
LEG_KEYS = {"hip_y_m", "hip_roll_drop_m", "hip_pitch_drop_m", "thigh_m", "shin_m", "ankle_roll_drop_m", "sole_drop_m",
            "foot_fwd_m", "foot_back_m", "foot_out_m", "foot_in_m"}
ARM_KEYS = {"shoulder_y_m", "shoulder_z_m", "upper_arm_m", "forearm_m"}
HEAD_KEYS = {"head_z_m", "head_h_m", "head_half_w_m", "head_fwd_m", "head_back_m"}
TORSO_KEYS = {"torso_fwd_m", "torso_back_m", "torso_half_w_m", "torso_top_m"}
LEG_JOINTS = {f"{s}_{j}" for s in "RL" for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll")}


def measured(m) -> dict[str, float]:
    """The geometry keys measured on a compiled MuJoCo model: every joint at zero (standing straight, arms
    down), the torso at the world's origin, the joints' anchors and the boxes where MuJoCo puts them. Both
    sides are measured and must be each other's mirror image."""
    import mujoco
    import numpy as np
    d = mujoco.MjData(m)
    d.qpos[:] = 0.0
    d.qpos[3] = 1.0
    mujoco.mj_kinematics(m, d)
    names = {m.joint(i).name for i in range(m.njnt)}
    at = lambda j: d.xanchor[m.joint(j).id]                               # noqa: E731

    def box(geom):
        g = m.geom(geom).id
        assert m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
        half = np.abs(d.geom_xmat[g].reshape(3, 3)) @ m.geom_size[g]
        return d.geom_xpos[g] - half, d.geom_xpos[g] + half

    sides = []
    for side, s in (("L", 1.0), ("R", -1.0)):                             # s: outboard is +y on the left
        yaw, roll, pitch, knee, ankle, aroll = (at(f"{side}_{j}") for j in (
            "hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll"))
        assert yaw[2] == 0.0 and all(abs(p[0]) < 1e-9 and abs(p[1] - yaw[1]) < 1e-9 for p in (roll, pitch, knee, ankle, aroll))
        lo, hi = box(f"{side}_sole")
        ys = sorted((s * (lo[1] - aroll[1]), s * (hi[1] - aroll[1])))     # inboard edge (negative), outboard edge
        k = {"hip_y_m": s * yaw[1], "hip_roll_drop_m": yaw[2] - roll[2], "hip_pitch_drop_m": roll[2] - pitch[2],
             "thigh_m": pitch[2] - knee[2], "shin_m": knee[2] - ankle[2], "ankle_roll_drop_m": ankle[2] - aroll[2],
             "sole_drop_m": aroll[2] - lo[2], "foot_fwd_m": hi[0] - aroll[0], "foot_back_m": aroll[0] - lo[0],
             "foot_out_m": ys[1], "foot_in_m": -ys[0]}
        if f"{side}_shoulder" in names:
            sh, el = at(f"{side}_shoulder"), at(f"{side}_elbow")
            fore = m.body(f"{side}_forearm").id
            hand = [d.geom_xpos[g] for g in range(m.ngeom)
                    if m.geom_bodyid[g] == fore and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]
            assert len(hand) == 1 and abs(sh[0]) < 1e-9                   # the console draws the shoulder at x = 0
            k.update({"shoulder_y_m": s * sh[1], "shoulder_z_m": sh[2], "upper_arm_m": sh[2] - el[2],
                      "forearm_m": el[2] - hand[0][2]})
        sides.append(k)
    assert sides[0] == pytest.approx(sides[1], abs=1e-9)
    out = sides[0]
    if "neck_yaw" in names:
        neck = at("neck_yaw")
        lo, hi = box("head_shell")
        out.update({"head_z_m": lo[2], "head_h_m": hi[2] - lo[2], "head_half_w_m": hi[1], "head_fwd_m": hi[0] - neck[0],
                    "head_back_m": neck[0] - lo[0]})
        assert abs(neck[0]) < 1e-9 and abs(neck[1]) < 1e-9 and abs(lo[1] + hi[1]) < 1e-9
    lo, hi = box("torso_housing")
    assert abs(lo[1] + hi[1]) < 1e-9
    out.update({"torso_fwd_m": hi[0], "torso_back_m": -lo[0], "torso_half_w_m": hi[1], "torso_top_m": hi[2]})
    return out


def assert_is_the_models(g: dict[str, float], m) -> None:
    """geometry() against a compiled model: 0.02 mm, and the torso's box, which is written to 0.1 mm, 0.07 mm."""
    want = measured(m)
    assert set(g) == set(want)
    for k, v in g.items():
        assert v == pytest.approx(want[k], abs=7e-5 if k in TORSO_KEYS else 2e-5), k


def test_the_torsos_box_does_not_hang_on_the_plants_last_digit():
    """Its centre and half length are on an edge of the plant's 0.01 mm rounding: a plant built on another
    machine may have either last digit one up or down, and the committed description must come out the same.
    (The legs-only body's, which is not committed, may still move by 0.1 mm.)"""
    import itertools
    plant = gen_robot_json.plant_root()
    want = gen_robot_json.geometry(plant)
    box = plant.find(".//geom[@name='torso_housing']")
    pos, size = box.get("pos").split(), box.get("size").split()
    for dc, dh in itertools.product((-1e-5, 0.0, 1e-5), repeat=2):
        box.set("pos", f"{float(pos[0]) + dc:.5f} {pos[1]} {pos[2]}")
        box.set("size", f"{float(size[0]) + dh:.5f} {size[1]} {size[2]}")
        assert gen_robot_json.geometry(plant) == want, (dc, dh)


def test_geometry_has_every_key_and_is_the_generators_constants():
    """The keys are the ones robo-control reads, and each is the constant the plant is generated from."""
    import dimensions_v6 as V
    from gen_plant_v6 import DesignParams
    g = json.loads(gen_robot_json.render())["geometry"]
    assert set(g) == LEG_KEYS | ARM_KEYS | HEAD_KEYS | TORSO_KEYS and len(g) == 24
    p = DesignParams()
    mm = {  # the CAD's constant for each, mm
        "hip_y_m": V.HIP_SEP / 2, "hip_roll_drop_m": V.HIP_YAW_Z - V.HIP_ROLL_Z, "hip_pitch_drop_m": V.ROLL_TO_PITCH,
        "thigh_m": V.THIGH, "shin_m": V.SHIN, "ankle_roll_drop_m": V.ANKLE_PITCH_TO_ROLL, "sole_drop_m": V.ANKLE_ROLL_Z,
        "foot_fwd_m": V.FOOT_TOE, "foot_back_m": V.FOOT_HEEL, "foot_out_m": V.FOOT_OUT, "foot_in_m": V.FOOT_IN,
        "shoulder_y_m": V.ARM_Y, "shoulder_z_m": V.ARM_SHOULDER_ABOVE_YAW, "upper_arm_m": V.ARM_UPPER,
        "forearm_m": V.ARM_FORE, "head_h_m": V.HEAD_BASE_T + V.HEAD_H, "head_half_w_m": V.HEAD_W / 2,
        "head_back_m": V.HEAD_D / 2, "torso_half_w_m": V.HOUSING_HW}
    for k, v in mm.items():
        assert g[k] == pytest.approx(v / 1e3, abs=6e-5 if k in TORSO_KEYS else 6e-6), k
    gen = {"hip_y_m": p.hip_sep / 2, "hip_roll_drop_m": p.d_yaw_roll, "hip_pitch_drop_m": p.d_roll_pitch, "thigh_m": p.thigh,
           "shin_m": p.shank, "ankle_roll_drop_m": p.d_ankle, "sole_drop_m": p.roll_h, "foot_fwd_m": p.foot_toe,
           "foot_back_m": p.foot_len - p.foot_toe, "foot_out_m": p.foot_w / 2 + p.foot_y_off,
           "foot_in_m": p.foot_w / 2 - p.foot_y_off}
    for k, v in gen.items():
        assert g[k] == pytest.approx(v, abs=6e-6), k


@pytest.mark.parametrize("body", ["v6ar", "v6legs"])
def test_geometry_is_where_mujoco_puts_the_bodies(body):
    """Against the compiled plant: a wrong sign, frame or key would be off by millimetres."""
    import mujoco
    g = json.loads(gen_robot_json.render(body))["geometry"]
    assert_is_the_models(g, mujoco.MjModel.from_xml_path(gen_robot_json.PLANTS[body]))


def test_a_change_of_any_length_arrives_at_its_own_key(monkeypatch):
    """Today's thigh and shin are equal, and so are the upper arm and the forearm, so the plant as it is would
    not show those pairs swapped. Here every length is different: the same generator's plant, compiled, still
    agrees with geometry() key by key, and no two keys have one value."""
    import functools
    import mujoco
    import build_v6_inertia as BI
    import dimensions_v6 as V
    from gen_plant_v6 import DesignParams, build_xml
    odd = dict(hip_sep=0.090, d_yaw_roll=0.046, d_roll_pitch=0.052, thigh=0.120, shank=0.100, d_ankle=0.059, roll_h=0.019,
               foot_len=0.140, foot_toe=0.082, foot_w=0.088, foot_y_off=0.0155, batt_layer_h=0.037, head_h=0.064)
    for k, v in {"ARM_UPPER": 150.0, "ARM_FORE": 170.0, "ARM_Y": 105.0, "ARM_SHOULDER_ABOVE_YAW": 141.5}.items():
        monkeypatch.setattr(V, k, v)
    monkeypatch.setattr(gen_robot_json, "DesignParams", functools.partial(DesignParams, **odd))
    xml = build_xml(BI.asdrawn(DesignParams(**odd)))
    monkeypatch.setattr(gen_robot_json, "plant_root", lambda body="v6ar": gen_robot_json.parse_plant(xml))
    g = gen_robot_json.description()["geometry"]
    assert_is_the_models(g, mujoco.MjModel.from_xml_string(xml))
    assert len(set(g.values())) == len(g), g
    now = json.loads(open(gen_robot_json.OUT).read())["geometry"]
    assert not [k for k in LEG_KEYS | ARM_KEYS if g[k] == now[k]]


def test_the_whole_robot_has_every_joint_and_the_legs_only_body_no_arms_or_head():
    """robo/robot.json describes the whole robot, as bipedd reports it. The legs-only body's description
    (--body v6legs) lists the twelve leg joints only, so the console draws no arms and no head, and it has
    no lengths for them; its torso is its own (torso v8)."""
    import protocol
    whole, legs = json.loads(gen_robot_json.render()), json.loads(gen_robot_json.render("v6legs"))
    assert [a["name"] for a in whole["actuators"]] == list(protocol.JOINT_NAMES)
    assert {"neck_yaw", "L_shoulder", "R_elbow"} <= {a["name"] for a in whole["actuators"]}
    assert [a["name"] for a in legs["actuators"]] == [n for n in protocol.JOINT_NAMES if n in LEG_JOINTS]
    assert len(legs["actuators"]) == 12
    assert set(legs["geometry"]) == LEG_KEYS | TORSO_KEYS
    assert {k: legs["geometry"][k] for k in LEG_KEYS} == {k: whole["geometry"][k] for k in LEG_KEYS}
    assert legs["geometry"]["torso_top_m"] < whole["geometry"]["torso_top_m"] - 0.05      # torso v8, v9
    for d in (whole, legs):
        d.pop("geometry"), d.pop("actuators")
    assert whole == legs


def test_another_body_never_overwrites_the_robots_description(tmp_path):
    with open(gen_robot_json.OUT) as f:
        before = f.read()
    with pytest.raises(SystemExit):
        gen_robot_json.main(["--body", "v6legs"])
    out = tmp_path / "legs.json"
    assert gen_robot_json.main(["--body", "v6legs", "-o", str(out)]) == 0
    assert out.read_text() == gen_robot_json.render("v6legs")
    assert gen_robot_json.main(["--check", "--body", "v6legs", "-o", str(out)]) == 0
    assert gen_robot_json.main(["--check", "-o", str(out)]) == 1
    with open(gen_robot_json.OUT) as f:
        assert f.read() == before


def test_test_target_is_a_make_target_here():
    desc = json.loads(gen_robot_json.render())
    assert desc["test_target"] == "bipedd-test"
    mk = open(os.path.join(ROOT, "mk", "bipedd.mk")).read()
    assert re.search(r"^bipedd-test:", mk, re.M)


def key_commands(desc):
    """Every console key command, as the console computes it (plain = CONSOLE_MAX_SPEED * Shift;
    Shift = key_scale * the range end in that direction), then as it reaches the firmware: the
    wire's milli-units."""
    sys.path.insert(0, os.path.join(ROOT, "link"))
    import protocol
    out = []
    for c in desc["intent_channels"]:
        if "key_scale" not in c:
            continue
        for end in (c["max"], c["min"]):
            for shift in (False, True):
                v = c["key_scale"] * end * (1.0 if shift else gen_robot_json.CONSOLE_MAX_SPEED)
                out.append((c["name"], "shift" if shift else "plain", v, protocol._milli(v) / 1000.0))
    return out


def test_key_scales_are_the_motion_channels_and_in_0_1():
    desc = json.loads(gen_robot_json.render())
    scales = {c["name"]: c["key_scale"] for c in desc["intent_channels"] if "key_scale" in c}
    assert set(scales) == {"vx", "vy", "wz"}
    assert all(0.0 < k <= 1.0 for k in scales.values())
    # the proposals are kept where they are trained; vx is raised out of the backward hole
    assert scales["vy"] == gen_robot_json.KEY_SCALE_WANTED["vy"]
    assert scales["wz"] == gen_robot_json.KEY_SCALE_WANTED["wz"]
    assert scales["vx"] >= gen_robot_json.KEY_SCALE_WANTED["vx"]


def test_every_key_command_is_one_the_envelope_accepts_unchanged():
    """Forward and back, sideways both ways, turns both ways, plain and Shift: the firmware's clamp
    (link/protocol.py's twin of linkproto clampToEnvelope / clampExtToEnvelope) leaves each as it
    came. None falls in a hole, where the firmware would snap it to 0 (a stand)."""
    sys.path.insert(0, os.path.join(ROOT, "link"))
    import protocol
    desc = json.loads(gen_robot_json.render())
    cmds = key_commands(desc)
    assert len(cmds) == 12
    for name, kind, v, wire in cmds:
        assert wire != 0.0, (name, kind, v)
        if name == "vx":
            got = protocol.clamp_to_envelope(wire, 0.0)[0]
        elif name == "wz":
            got = protocol.clamp_to_envelope(0.0, wire)[1]
        else:
            got = protocol.clamp_ext_to_envelope(protocol.Command(seq=1, vx=0.0, wz=0.0, flags=0, vy=wire))[0]
        assert got == wire, (name, kind, v, wire, got)


def test_the_proposed_vx_scale_would_put_a_plain_back_key_in_the_hole():
    """Why vx is not the proposed 0.6: a plain back key would ask for 0.144 m/s, which the firmware
    snaps to a stand. The generator's key_scales() raises it to the next 0.05 step that clears the hole."""
    sys.path.insert(0, os.path.join(ROOT, "link"))
    import protocol
    env = gen_robot_json.envelope()
    plain_back = -gen_robot_json.CONSOLE_MAX_SPEED * gen_robot_json.KEY_SCALE_WANTED["vx"] * env.V_BACK_MAX
    assert protocol.clamp_to_envelope(plain_back, 0.0)[0] == 0.0
    k = gen_robot_json.key_scales(env)["vx"]
    assert k - gen_robot_json.KEY_SCALE_STEP < env.V_BACK_MIN / (gen_robot_json.CONSOLE_MAX_SPEED * env.V_BACK_MAX) <= k


def test_the_sim_recipe_keeps_the_twin_on_loopback():
    desc = json.loads(gen_robot_json.render())
    twin, adapter = desc["launch"]["sim"]
    assert twin["cmd"][twin["cmd"].index("--bind") + 1] == "127.0.0.1"
    assert adapter["cmd"][adapter["cmd"].index("--board") + 1].startswith("127.0.0.1:")
    assert adapter["bus"] == "listen" and desc["launch"]["real"] == []
    # The twin's flight records go to bipedd on loopback, on a port of the run's own: never the default 4220,
    # which a collector (mira's flight_collector.py) or the lab's bipedd may hold.
    flight = twin["cmd"][twin["cmd"].index("--flight") + 1]
    assert flight == "127.0.0.1:{port:flight}"
    assert adapter["cmd"][adapter["cmd"].index("--flight-port") + 1] == "{port:flight}"
    assert adapter["cmd"][adapter["cmd"].index("--flight-bind") + 1] == "127.0.0.1"
