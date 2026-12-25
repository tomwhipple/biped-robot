"""Printability audit for the torso parts on cad/common/check_printability.py
(its thresholds and algorithm) against build/v6/stl/: this module registers the
parts' ORIENT entries and audits each.

    .venv/bin/python cad/v6/audit_torso.py                # the torso's parts (torso_v9.PIECES), yaw_bearing_housing, head parts
    .venv/bin/python cad/v6/audit_torso.py frame_v9
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import paths  # noqa: E402

import numpy as np  # noqa: E402
from common import check_printability as CP  # noqa: E402

CP.STL = paths.V6_STL
import torso_v9  # noqa: E402

RX180 = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)   # deck-top-down
IDENT = np.eye(3)                                              # base-down

CP.ORIENT.update({
    **{n: (np.array(torso_v9.PRINT_ORIENT[n], float), "torso_v9.PRINT_ORIENT") for n in torso_v9.PIECES},
    "yaw_bearing_housing": (RX180, "upside down: the face against the pelvis on bed"),
    "head": (IDENT, "base down: neck-horn plate on bed"),
    "head_shell": (IDENT, "base down: neck-horn plate on bed"),
    "head_face": (IDENT, "face plate flat on bed, camera bosses up"),
    "neck_collar": (IDENT, "flange down, flat, no supports"),
})


def run(names=None):
    names = names or [*torso_v9.PIECES, "yaw_bearing_housing", "head", "head_shell", "head_face"]
    bad = {}
    for name in names:
        path = os.path.join(CP.STL, CP.PRINT_STL.get(name, f"{name}.stl"))
        if not os.path.exists(path):
            print(f"{name}: ** no STL at {path} -- run the part's __main__ first **")
            continue
        f = CP.audit(name)
        if f:
            bad[name] = f
    print()
    if bad:
        print("SAG RISKS FOUND:")
        for name, fs in bad.items():
            for kind, a, desc in fs:
                print(f"  {name:12s} {kind:8s} {desc}")
        return False
    print("ALL TORSO PARTS PRINT CLEAN")
    return True


if __name__ == "__main__":
    ok = run(sys.argv[1:] or None)
    sys.exit(0 if ok else 1)
