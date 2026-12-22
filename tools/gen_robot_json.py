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

    tools/gen_robot_json.py           write robo/robot.json
    tools/gen_robot_json.py --check   exit 1 when robo/robot.json is not what it would write

tests/test_robot_json.py runs --check's comparison.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "link"))
sys.path.insert(0, HERE)

import bus_cal  # noqa: E402
import protocol  # noqa: E402

OUT = os.path.join(ROOT, "robo", "robot.json")
MECH_H = os.path.join(ROOT, "firmware", "main", "mech_envelope.h")
GUARD_H = os.path.join(ROOT, "firmware", "components", "battguard", "include", "battguard", "guard.h")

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


def description() -> dict:
    if tuple(protocol.JOINT_NAMES) != tuple(bus_cal.BUS_NAMES):
        raise RuntimeError("link/protocol.py JOINT_NAMES and tools/bus_cal.py BUS_NAMES disagree")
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
            for j, (lo, hi) in mech.items()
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


def render() -> str:
    return json.dumps(description(), indent=2) + "\n"


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--check", action="store_true", help="exit 1 when robo/robot.json is stale")
    a = p.parse_args(argv)
    text = render()
    if a.check:
        try:
            old = open(OUT).read()
        except OSError:
            old = ""
        if old != text:
            print(f"{OUT} is stale: run tools/gen_robot_json.py", file=sys.stderr)
            return 1
        return 0
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT + ".tmp", "w") as f:
        f.write(text)
    os.replace(OUT + ".tmp", OUT)
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
