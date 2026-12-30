#!/usr/bin/env python3
"""A lab session's `lab/pose/<robot>` stream (and each camera's processed frames) as JSON lines.

    <robo-control>/.venv/bin/python lab_pose_export.py SESSION_DIR ROBO_CONTROL_DIR [--robot biped]

Runs under robo-control's interpreter (it has mcap and the message classes; this repo's venv
does not) and only reads: the session's bus.mcap through robo-control's own reader. Lines:
{"kind": "pose", "t", "camera", "x_mm", "y_mm", "z_mm", "q": [w,x,y,z], "tag_ids", "ambiguous",
"calibrated"} and {"kind": "frame", "t", "camera"}. getup_score.py runs this itself.
"""
import argparse
import json
import os
import sys


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("robo_control")
    ap.add_argument("--robot", default="biped")
    a = ap.parse_args(argv)
    sys.path[:0] = [a.robo_control, os.path.join(a.robo_control, "build", "gen", "py")]
    from robo.logger import reader

    want = f"lab/pose/{a.robot}"
    for rec in reader.iter_messages(a.session):
        key, m = rec.key, rec.message
        if key.endswith(want):
            out = dict(kind="pose", camera=m.camera, x_mm=m.x_m * 1000, y_mm=m.y_m * 1000, z_mm=m.z_m * 1000,
                       q=[m.qw, m.qx, m.qy, m.qz], tag_ids=list(m.tag_ids), ambiguous=m.ambiguous, calibrated=m.calibrated)
        elif "/lab/camera/" in key and key.endswith("/tags"):
            out = dict(kind="frame", camera=m.camera)
        else:
            continue
        out["t"] = (m.header.source_time_ns or rec.publish_time) / 1e9
        print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
