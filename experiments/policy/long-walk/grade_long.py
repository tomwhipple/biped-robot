"""Twelve-second walks inside the firmware's speed clamp (planner 2026-12-25).

grade.py's walking probes last 2.5 gait cycles to 4 s, so a student that falls late in a walk passes them. These
walk 12 s at 0.24 m/s (the firmware's clamp for the 0.05-0.24 recipes), 12 s at 0.18, and 12 s at 0.24 while
turning left / right at 0.3 rad/s, then stop, on the robot's servo speed (grade.py `* robot`). Everything else is
grade.py as is; ONLY defaults to these probes.

    RUNS=<students> SHAPE_HZ=8 GRADE_XML=bimo_biped_v6legs_meas_sole.xml GRADE_PLANT_TERMS="sag_L=6.4,sag_R=2.9" \
    JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= WORKERS=12 python experiments/policy/long-walk/grade_long.py 16 out.json runs
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "shaper-train"))
import grade  # noqa: E402

_CMD = {"long 0.24 robot": dict(vx=0.24), "long 0.18 robot": dict(vx=0.18),
        "long 0.24 turn L robot": dict(vx=0.24, wz=0.3), "long 0.24 turn R robot": dict(vx=0.24, wz=-0.3)}
for _n, _c in _CMD.items():
    grade.PROBES[_n] = dict(cmd_schedule=[(0.0, grade.STAND_CMD), (2.0, grade._dir(**_c)), (14.0, grade.STAND_CMD)],
                            run_s=17.0, **grade._RS)
os.environ.setdefault("ONLY", ",".join(_CMD))

if __name__ == "__main__":   # the pool may spawn: keep main() behind the guard
    sys.argv = ["grade.py"] + sys.argv[1:]
    grade.main()
