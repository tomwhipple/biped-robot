"""robo/robot.json, the biped's description for robo-control, is generated (tools/gen_robot_json.py)
from the repository's sources of truth; this fails when the committed file is stale, and holds
bipedd's own channel table (pi/bipedd/src/link_rules.cpp) to it."""
import json
import os
import re
import sys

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
