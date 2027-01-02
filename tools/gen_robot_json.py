#!/usr/bin/env python3
"""Writes robo/robot.json, the biped's description for robo-control (its docs/interfaces.md
section 3), from the repository's own sources of truth, so no joint name, limit or range in it is
typed by hand:

    the joints, in bus order       link/protocol.py JOINT_NAMES (checked against tools/bus_cal.py)
    their limits                   firmware/main/mech_envelope.h kMechLo / kMechHi: the bench's
                                   clamp, the widest the firmware drives a joint (the policy's own
                                   range is narrower; the plant's ctrlrange)
    the intent channels' ranges    the deployed command envelope (`make envelope`:
                                   build/policy/deployed/linkproto/cmd_envelope.py) and
                                   protocol.py FOOT_D_MAX; bipedd clamps to the same numbers
                                   (pi/bipedd/src/link_rules.cpp, from cmd_envelope.h)
    the pack's levels              firmware/components/battguard guard.h kWarn3S / kLand3S
    the channels' key_scale        the console's proposed key speeds, raised where a key would
                                   fall in the envelope's hole (key_scales())
    the segment lengths            what the plant is generated from: sim/gen_plant_v6.py DesignParams
    (`geometry`)                   and cad/v6/dimensions_v6.py; the head's place and box and the
                                   torso's box, which have no constant of their own, from the built
                                   plant (`make plant`); geometry()

    tools/gen_robot_json.py           write robo/robot.json
    tools/gen_robot_json.py --check   exit 1 when robo/robot.json is not what it would write
    tools/gen_robot_json.py --body v6legs -o FILE
                                      the description of the legs-only body: no arm or neck joints,
                                      no arm or head lengths. robo/robot.json is the whole robot's

tests/test_robot_json.py runs --check's comparison, and holds `geometry` to MuJoCo's compiled model.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _d in (os.path.join("cad", "v6"), "sim", "", "link", "tools"):
    sys.path.insert(0, os.path.join(ROOT, _d))

import bus_cal  # noqa: E402
import dimensions_v6 as V  # noqa: E402
import paths  # noqa: E402
import protocol  # noqa: E402
from gen_plant_v6 import DesignParams  # noqa: E402

OUT = os.path.join(ROOT, "robo", "robot.json")
MECH_H = os.path.join(ROOT, "firmware", "main", "mech_envelope.h")
GUARD_H = os.path.join(ROOT, "firmware", "components", "battguard", "include", "battguard", "guard.h")

# The bodies a description can be of, and each one's built plant: the robot as designed (torso v9, arms,
# head), which robo/robot.json describes, and the legs-only body (torso v8).
PLANTS = {"v6ar": paths.v6_plant("bimo_biped_v6ar.xml"), "v6legs": paths.v6_plant("bimo_biped_v6legs.xml")}

# The pack: a 3S LiPo (docs/wiring.md "The pack"), 3.7 V a cell nominal, 4.2 V full.
CELLS = 3


def mech_envelope(path: str = MECH_H) -> dict[str, tuple[float, float]]:
    """kMechLo / kMechHi in degrees, by bus joint (the same reading as tools/getup_track.py's)."""
    text = open(path).read()
    rows = {}
    for nm in ("kMechLo", "kMechHi"):
        m = re.search(nm + r"\[obs::kNumBusJoints\]\s*=\s*\{(.*?)\};", text, re.S)
        if not m:
            raise RuntimeError(f"{nm} not found in {path}")
        body = re.sub(r"//[^\n]*", "", m.group(1))
        rows[nm] = [float(v) for v in re.findall(r"(-?\d+(?:\.\d*)?)f\s*\*\s*kDeg", body)]
        if len(rows[nm]) != len(protocol.JOINT_NAMES):
            raise RuntimeError(f"{path}: {len(rows[nm])} {nm} rows for {len(protocol.JOINT_NAMES)} joints")
    return {n: (lo, hi) for n, lo, hi in zip(protocol.JOINT_NAMES, rows["kMechLo"], rows["kMechHi"])}


def guard_levels(path: str = GUARD_H) -> tuple[float, float]:
    """battguard's 3S warn and land levels, volts."""
    text = open(path).read()
    out = []
    for nm in ("kWarn3S", "kLand3S"):
        m = re.search(nm + r"\s*=\s*(\d+)", text)
        if not m:
            raise RuntimeError(f"{nm} not found in {path}")
        out.append(int(m.group(1)) / 10.0)          # decivolts
    return out[0], out[1]


def envelope():
    """The deployed command envelope's Python twin (cmd_envelope.py)."""
    path = protocol.envelope_path()
    if not os.path.exists(path):
        raise SystemExit(f"{path} is missing: run `make envelope`")
    spec = importlib.util.spec_from_file_location("cmd_envelope", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def r(x: float, nd: int = 4) -> float:
    """A JSON number without float noise."""
    v = round(float(x), nd)
    return 0.0 if v == 0 else v


# The console's keys (robo-control): a held key asks for CONSOLE_MAX_SPEED * key_scale * the
# channel's range end in that direction (max going +, min going -), Shift for key_scale * that end.
# CONSOLE_MAX_SPEED is the console's max-speed setting at its default.
CONSOLE_MAX_SPEED = 0.6
# The key speeds proposed by the console's author, at the current envelope about 0.25 m/s forward,
# 0.12 m/s sideways, 0.3 rad/s on a plain key. They are a taste, not derived; key_scales() raises
# one only where a key would ask for an untrained speed.
KEY_SCALE_WANTED = {"vx": 0.6, "vy": 0.8, "wz": 0.5}
KEY_SCALE_STEP = 0.05


def key_bands(env) -> dict[str, list[tuple[float, float, float]]]:
    """Per keyed channel, per direction: (range end, band min, band max) as magnitudes. Under a
    band's minimum is the policy's untrained hole: the firmware's clamp (linkproto
    clampToEnvelope / clampExtToEnvelope, link/protocol.py clamp_to_envelope) snaps such a command
    to 0, a stand, and bipedd passes it on as it came (it clamps to the range only). wz has no
    hole (turning in place is trained)."""
    return {
        "vx": [(env.V_FWD_MAX, env.V_FWD_MIN, env.V_FWD_MAX), (env.V_BACK_MAX, env.V_BACK_MIN, env.V_BACK_MAX)],
        "vy": [(env.VY_MAX, env.VY_MIN, env.VY_MAX)] * 2,
        "wz": [(env.W_MAX, 0.0, env.W_MAX)] * 2,
    }


def key_scales(env) -> dict[str, float]:
    """Each keyed channel's key_scale: the wanted one, raised to the next KEY_SCALE_STEP where a
    plain key (CONSOLE_MAX_SPEED of the Shift speed) would ask for a speed in a hole, in either
    direction; a plain key and a Shift key then both ask for a speed the policy was trained on.

    The binding case is backward vx: the backward band is [V_BACK_MIN, V_BACK_MAX] = [0.15, 0.4]
    m/s, so at the wanted 0.6 a plain back key asks for 0.6 * 0.6 * 0.4 = 0.144 m/s, inside the
    hole, and the robot would stand instead of walking back. It needs key_scale >=
    V_BACK_MIN / (CONSOLE_MAX_SPEED * V_BACK_MAX) = 0.625, so 0.65: plain keys 0.273 m/s forward,
    0.156 back, Shift 0.455 and 0.26. A max-speed setting below the default can still put a plain
    back key into the hole; the firmware then holds a stand, which is safe, and Shift still walks."""
    out = {}
    for name, bands in key_bands(env).items():
        need = max(lo / (CONSOLE_MAX_SPEED * end) for end, lo, _hi in bands)
        floor = math.ceil(need / KEY_SCALE_STEP - 1e-9) * KEY_SCALE_STEP
        k = r(max(KEY_SCALE_WANTED[name], floor), 2)
        if k > 1.0:
            raise RuntimeError(f"{name}: no key_scale <= 1 keeps a plain key out of the hole (needs {need:.3f})")
        out[name] = k
    return out


def label(joint: str) -> str:
    side, _, rest = joint.partition("_")
    if side in ("R", "L"):
        return f"{'right' if side == 'R' else 'left'} {rest.replace('_', ' ')}"
    return joint.replace("_", " ")


def parse_plant(mjcf: str) -> ET.Element:
    """A plant's MJCF, without its comments: they hold "--", which MuJoCo takes and XML does not."""
    return ET.fromstring(re.sub(r"<!--.*?-->", "", mjcf, flags=re.S))


def plant_root(body: str = "v6ar") -> ET.Element:
    """The body's built plant."""
    path = PLANTS[body]
    if not os.path.exists(path):
        raise SystemExit(f"{path} is missing: run `make plant`")
    with open(path) as f:
        return parse_plant(f.read())


def plant_joints(plant: ET.Element) -> list[str]:
    """The bus joints the plant has, in bus order."""
    have = {j.get("name") for j in plant.iter("joint")}
    return [n for n in protocol.JOINT_NAMES if n in have]


def _xyz(e: ET.Element, attr: str) -> list[float]:
    return [float(v) for v in e.get(attr, "0 0 0").split()]


def _plant_box(plant: ET.Element, name: str) -> tuple[list[float], list[float]]:
    """(low corner, high corner) of a box geom in its body's frame, metres."""
    g = plant.find(f".//geom[@name='{name}']")
    if g is None or g.get("type") != "box" or g.get("euler") or g.get("quat"):
        raise RuntimeError(f"the plant has no upright box geom {name}")
    c, h = _xyz(g, "pos"), _xyz(g, "size")
    return [a - b for a, b in zip(c, h)], [a + b for a, b in zip(c, h)]


def geometry(plant: ET.Element) -> dict[str, float]:
    """The segment lengths the console poses its figure with (robo-control docs/interfaces.md section 3,
    `Build` in its robo/console/schematic/biped.py): metres, all positive, in the torso's frame (x forward,
    y left, z up, origin on the centre line at the hip yaw axes' height, which is the plant's torso body).
    A `drop` is a distance down; `out` is away from the centre line and `in` toward it, on either foot.

    The legs are DesignParams' (tests/test_v6_design_gates.py holds them to dimensions_v6.py) and the arms
    dimensions_v6's, which build_v6_inertia.asdrawn() gives the plant. Three things have no constant: the
    torso's box (the box round the printed torso) and the head's box, which sim/fit_cad_collision.py fits to
    the CAD parts, and the height of the head's body, a sum inside the generator's _head(). Those are read
    from the built plant. The plant's head stands 8.7 mm higher than the CAD's neck horn face
    (dimensions_v6 NECK_HORN_Z); the figure is the plant's. A body without arms or a head has none of their
    keys."""
    p = DesignParams()
    if p.hip_z:
        raise RuntimeError("the hip yaw axes are not at the torso body's origin (hip_z)")
    joints = plant_joints(plant)
    lo, hi = _plant_box(plant, "torso_housing")
    g = {
        "hip_y_m": p.hip_sep / 2,
        "hip_roll_drop_m": p.d_yaw_roll,
        "hip_pitch_drop_m": p.d_roll_pitch,
        "thigh_m": p.thigh,
        "shin_m": p.shank,
        "ankle_roll_drop_m": p.d_ankle,
        "sole_drop_m": p.roll_h,
        "foot_fwd_m": p.foot_toe,
        "foot_back_m": p.foot_len - p.foot_toe,
        "foot_out_m": p.foot_w / 2 + p.foot_y_off,
        "foot_in_m": p.foot_w / 2 - p.foot_y_off,
    }
    if "L_shoulder" in joints:
        g.update({
            "shoulder_y_m": V.ARM_Y / 1e3,
            "shoulder_z_m": V.ARM_SHOULDER_ABOVE_YAW / 1e3,
            "upper_arm_m": V.ARM_UPPER / 1e3,
            "forearm_m": V.ARM_FORE / 1e3,
        })
    if "neck_yaw" in joints:
        head = plant.find(".//body[@name='head']")
        hlo, hhi = _plant_box(plant, "head_shell")
        g.update({
            "head_z_m": _xyz(head, "pos")[2] + hlo[2],
            "head_h_m": hhi[2] - hlo[2],
            "head_half_w_m": (hhi[1] - hlo[1]) / 2,
            "head_fwd_m": hhi[0],
            "head_back_m": -hlo[0],
        })
    g.update({
        "torso_fwd_m": hi[0],
        "torso_back_m": -lo[0],
        "torso_half_w_m": (hi[1] - lo[1]) / 2,
        "torso_top_m": hi[2],
    })
    # The torso's box to 0.1 mm: its centre and half length along x lie on an edge of the plant's own 0.01 mm
    # rounding, so the last digit could differ on another machine.
    return {k: r(v, 4 if k.startswith("torso_") else 5) for k, v in g.items()}


def description(body: str = "v6ar") -> dict:
    if tuple(protocol.JOINT_NAMES) != tuple(bus_cal.BUS_NAMES):
        raise RuntimeError("link/protocol.py JOINT_NAMES and tools/bus_cal.py BUS_NAMES disagree")
    plant = plant_root(body)
    joints = plant_joints(plant)
    if body == "v6ar" and joints != list(protocol.JOINT_NAMES):
        raise RuntimeError(f"{PLANTS[body]} lacks {sorted(set(protocol.JOINT_NAMES) - set(joints))}")
    env = envelope()
    fd = protocol.FOOT_D_MAX
    warn_v, land_v = guard_levels()
    mech = mech_envelope()
    keys = key_scales(env)

    def ch(name, lo, hi, default, hold, unit, text):
        c = {"name": name, "min": r(lo), "max": r(hi), "default": r(default), "hold": hold}
        if unit:
            c["unit"] = unit
        c["label"] = text
        if name in keys:
            c["key_scale"] = keys[name]
        return c

    return {
        "id": "biped",
        "name": "Biped",
        "kind": "biped",
        "repo_dir": "robot",
        "generated_by": "tools/gen_robot_json.py",
        # what robo-control's `make robots-test` runs in this repo
        "test_target": "bipedd-test",
        "intent_channels": [
            ch("vx", -env.V_BACK_MAX, env.V_FWD_MAX, 0, False, "m/s", "forward"),
            ch("vy", -env.VY_MAX, env.VY_MAX, 0, False, "m/s", "sideways"),
            ch("wz", -env.W_MAX, env.W_MAX, 0, False, "rad/s", "turn (+ = left)"),
            ch("crouch", env.CROUCH_MIN, 1.0, 1.0, True, "", "stance height (1 = standing)"),
            ch("lift", -1, 1, 0, False, "", "swing foot (-1 left, +1 right)"),
            ch("foot_dx", -fd, fd, 0, False, "m", "swing foot forward"),
            ch("foot_dz", -fd, fd, 0, False, "m", "swing foot higher"),
            ch("arm", 0, 1, 0, True, "", "armed (1) or benched (0)"),
        ],
        "home": {"crouch": 1.0, "arm": 0},
        "actuators": [
            {"name": j, "unit": "rad", "min": r(math.radians(lo)), "max": r(math.radians(hi)),
             "label": label(j)}
            for j, (lo, hi) in mech.items() if j in joints
        ],
        "sensors": [
            {"name": "up_x", "unit": "", "min": -1, "max": 1, "label": "torso up vector x"},
            {"name": "up_y", "unit": "", "min": -1, "max": 1, "label": "torso up vector y"},
            {"name": "up_z", "unit": "", "min": -1, "max": 1, "label": "torso up vector z (1 = upright)"},
            {"name": "vbat", "unit": "V", "min": r(land_v - 1.0, 1), "max": r(CELLS * 4.2, 2),
             "label": "servo bus"},
            {"name": "pack", "unit": "V", "min": r(land_v - 1.0, 1), "max": r(CELLS * 4.2, 2),
             "warn_below": warn_v, "label": "pack"},
            {"name": "rail", "unit": "V", "min": 0, "max": r(CELLS * 4.2, 2), "label": "servo rail (power lite)"},
            {"name": "batt_level", "unit": "", "min": 0, "max": 3, "warn_above": 0.5,
             "label": "battery guard (0 ok, 1 warn, 2 landing, 3 safe)"},
            {"name": "loop_late_pct", "unit": "%", "min": 0, "max": 100, "label": "control ticks late"},
        ],
        "power": {"cells": CELLS, "nominal_v": r(CELLS * 3.7, 2), "min_v": land_v,
                  "max_v": r(CELLS * 4.2, 2), "warn_v": warn_v},
        # the segment lengths of the console's figure, metres
        "geometry": geometry(plant),
        "limits": {"envelope_run": env.RUN, "stale_ms": protocol.STALE_MS, "relax_ms": protocol.RELAX_MS},
        "launch": {
            "sim": [
                {"name": "twin",
                 "cmd": ["{python}", "{repo}/link/link_twin.py", "--bind", "127.0.0.1",
                         "--port", "{port:board}", "--tlm-port", "{port:beacon}", "--power", "--quiet",
                         "--flight", "127.0.0.1:{port:flight}",
                         "--ready-file", "{run_dir}/twin.ready"],
                 "ready_file": "{run_dir}/twin.ready"},
                {"name": "adapter", "bus": "listen",
                 "cmd": ["{build}/bipedd/bipedd", "--board", "127.0.0.1:{port:board}",
                         "--tlm-port", "{port:beacon}",
                         # the twin's flight records, on a port of the run's own on loopback (never 4220:
                         # a collector, or the lab's bipedd, may hold it on this machine)
                         "--flight-port", "{port:flight}", "--flight-bind", "127.0.0.1",
                         "--robot-id", "{robot_id}", "--simulated",
                         "--description-commit", "{commit}"]},
            ],
            "real": [],
        },
    }


def render(body: str = "v6ar") -> str:
    return json.dumps(description(body), indent=2) + "\n"


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--check", action="store_true", help="exit 1 when the file is stale")
    p.add_argument("--body", choices=sorted(PLANTS), default="v6ar",
                   help="v6ar: the whole robot (robo/robot.json); v6legs: the legs-only body (needs -o)")
    p.add_argument("-o", "--out", help="the file to write or check (default: robo/robot.json, for v6ar)")
    a = p.parse_args(argv)
    if a.body != "v6ar" and not a.out:
        p.error(f"--body {a.body} needs -o: robo/robot.json describes the whole robot")
    out = os.path.abspath(a.out or OUT)
    text = render(a.body)
    if a.check:
        try:
            old = open(out).read()
        except OSError:
            old = ""
        if old != text:
            print(f"{out} is stale: run tools/gen_robot_json.py", file=sys.stderr)
            return 1
        return 0
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out + ".tmp", "w") as f:
        f.write(text)
    os.replace(out + ".tmp", out)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
