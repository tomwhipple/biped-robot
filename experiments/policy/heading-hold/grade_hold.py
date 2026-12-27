"""grade.py's walks with the firmware's heading hold around the policy (planner 2026-12-26).

The firmware has run an IMU heading loop around the walking policy since 2026-11-09 (PR #247, on at boot, k 1.0):
firmware/components/flailguard/include/flailguard/heading_hold.h, applied in ctrl_task.cpp after the command slew and
before the gait clock. grade.py never had it, so its long walks and heading numbers were of the bare policy. This wrapper
adds that loop, tick for tick: capture the heading when a walk command begins, advance the reference with the commanded
turn, add wz = clamp(-k * error, +-0.5), clamp the total to +-1.0, off at a stand.

Not modelled: the firmware's walk recovery switching the hold off, and the tick between the IMU sample and the command
(the hold here reads the yaw one 20 ms tick before the gyro of the same frame).

    HOLD_K        gain, default 1.0 (the firmware's); 0 = no hold, which must reproduce the plain grade
    HOLD_DRIFT    deg/s added to the measured heading (the fused yaw is dead-reckoned), default 0
    HOLD_PROBES   long (default; long-walk/grade_long.py's four 12 s walks) | grade (grade.py's own, chosen with ONLY / COMPASS)

    RUNS=<students> SHAPE_HZ=8 GRADE_XML=bimo_biped_v6legs_meas_sole.xml GRADE_PLANT_TERMS="sag_L=6.4,sag_R=2.9" \
    JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= WORKERS=12 python experiments/policy/heading-hold/grade_hold.py 8 out.json runs
"""
import math
import os
import sys

_H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_H, "..", "shaper-train"))
if os.environ.get("HOLD_PROBES", "long") == "long":
    sys.path.insert(0, os.path.join(_H, "..", "long-walk"))
    import grade_long  # noqa: E402,F401  (adds the long probes and defaults ONLY to them)
import grade  # noqa: E402

K = float(os.environ.get("HOLD_K", "1.0"))
DRIFT = math.radians(float(os.environ.get("HOLD_DRIFT", "0")))
WZ_MAX, WZ_TOTAL = 0.5, 1.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class HeadingHold:
    """flailguard::HeadingHold."""

    def __init__(self, k=K, wz_max=WZ_MAX):
        self.k, self.wz_max = k, wz_max
        self.active, self.ref, self.err = False, 0.0, 0.0

    def update(self, yaw, cmd_wz, walking, dt):
        if not walking:
            self.active, self.err = False, 0.0
            return 0.0
        if not self.active:
            self.active, self.ref = True, yaw
        else:
            self.ref = wrap(self.ref + cmd_wz * dt)
        self.err = wrap(yaw - self.ref)
        return max(-self.wz_max, min(self.wz_max, -self.k * self.err))


class _Fw:
    """Stands in for the command slew in _episode_loop: the run's own slew (if any), then the hold."""

    def __init__(self, env, slew):
        self.env, self.slew, self.hold, self.t = env, slew, HeadingHold(), 0.0

    def command(self, c):
        c = _fw_command(self.slew, c) if self.slew is not None else tuple(c)
        self.t += grade.DT
        yaw = grade.body_yaw(self.env.data.qpos[3:7]) + DRIFT * self.t
        walking = not grade.S.stand_gate(c, self.env.cmd_stand_band)
        w = c[2] + self.hold.update(yaw, c[2], walking, grade.DT)
        return (c[0], c[1], max(-WZ_TOTAL, min(WZ_TOTAL, w)) if walking else c[2]) + tuple(c[3:])


_fw_command, _loop = grade.fw_command, grade._episode_loop


def _fw(slew, c):
    return slew.command(c) if isinstance(slew, _Fw) else _fw_command(slew, c)


def _held_loop(env, *a, slew=None, **kw):
    return _loop(env, *a, slew=_Fw(env, slew), **kw)


if K != 0.0:
    grade.fw_command, grade._episode_loop = _fw, _held_loop

if __name__ == "__main__":   # the pool may spawn: keep main() behind the guard
    sys.argv = ["grade.py"] + sys.argv[1:]
    grade.main()
