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


def test_the_sim_recipe_keeps_the_twin_on_loopback():
    desc = json.loads(gen_robot_json.render())
    twin, adapter = desc["launch"]["sim"]
    assert twin["cmd"][twin["cmd"].index("--bind") + 1] == "127.0.0.1"
    assert adapter["cmd"][adapter["cmd"].index("--board") + 1].startswith("127.0.0.1:")
    assert adapter["bus"] == "listen" and desc["launch"]["real"] == []
