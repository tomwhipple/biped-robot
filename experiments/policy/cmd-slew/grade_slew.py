"""Any student under the firmware's command slew, trained with it or not (planner 2026-12-25, #266).

grade.py runs the slew only for a run whose config.json has `cmd_slew`. This wrapper puts one set of rates under
every run it grades, in the firmware's order (grade.fw_command), so a stock student can be compared with a
slew-trained one on the same command. CMD_SLEW=0 grades every run without the slew. With OUT_GAIN set, the
walking probes also carry the loop gain of x15-margin/grade_gain.py. Everything else is grade.py as is.

    CMD_SLEW=0.5,0.4,1.5 RUNS=<students> ONLY=... SHAPE_HZ=8 GRADE_XML=bimo_biped_v6legs_meas_sole.xml \
    GRADE_PLANT_TERMS="sag_L=6.4,sag_R=2.9" JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= WORKERS=12 \
    python experiments/policy/cmd-slew/grade_slew.py 8 out.json runs

The firmware runs the slew when `make deploy` finds rates in the run's config.json, or is given them for a
run trained without (`make deploy RUN=<run> CMD_SLEW=0.5,0.4,1.5`): that deploy is what is graded here.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "shaper-train"))
import grade  # noqa: E402

RATES = grade.ck.parse_slew(None if os.environ["CMD_SLEW"] in ("", "0") else os.environ["CMD_SLEW"])
grade.slew_rates = lambda run: RATES
if os.environ.get("OUT_GAIN"):
    for _k in list(grade.DIRS) + ["walk 0.3 -> stop"]:
        grade.PROBES[_k] = dict(grade.PROBES[_k], out_gain=float(os.environ["OUT_GAIN"]))

if __name__ == "__main__":   # the pool may spawn: keep main() behind the guard
    sys.argv = ["grade.py"] + sys.argv[1:]
    grade.main()
