"""Leg odometry (#88): link/leg_odom.py against the plant's own kinematics, its firmware twin's table and
constants, and one recorded robot walk the overhead tracker saw. The simulated walks with a known pose are in
sim/sil/test_leg_odom_sil.py; the C++ side is firmware/host/test_legodom.cpp."""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "link"))

import leg_odom as L  # noqa: E402

PLANT = ROOT / "build" / "v6" / "sim" / "bimo_biped_v6legs_meas_sole.xml"
CPP = (ROOT / "firmware" / "host" / "test_legodom.cpp").read_text()
HDR = (ROOT / "firmware" / "components" / "legodom" / "include" / "legodom" / "legodom.h").read_text()
NUM = r"[-+]?\d+\.?\d*(?:e[-+]?\d+)?f"
LEVEL = (1.0, 0.0, 0.0, 0.0)


def test_fk_is_the_plants():
    """leg_fk lands on the centre of the plant's contact sole, in the torso frame, at random joint angles."""
    mujoco = pytest.importorskip("mujoco")
    m = mujoco.MjModel.from_xml_path(str(PLANT))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = rng.uniform(-0.6, 0.6, 12)
        mujoco.mj_resetData(m, d)
        d.qpos[3:7] = LEVEL
        for n, v in zip(L.LEG, q):
            d.joint(n).qpos[0] = v
        mujoco.mj_kinematics(m, d)
        torso = d.body("torso")
        for side, ix, s in (("L", L._IL, 1.0), ("R", L._IR, -1.0)):
            foot = d.body(f"{side}_foot")
            p = foot.xpos + foot.xmat.reshape(3, 3) @ _sole_centre(m, side)
            want = torso.xmat.reshape(3, 3).T @ (p - torso.xpos)
            np.testing.assert_allclose(L.leg_fk(*(q[i] for i in ix), s), want, atol=1e-9)


def _sole_centre(m, side):
    """In the foot's frame: the middle of the foot plate, at the height of the contact pads' under face."""
    import mujoco
    pads = [g for g in (m.geom(i) for i in range(m.ngeom)) if g.name.startswith(f"{side}_pad_")]
    assert pads and all(g.type[0] == mujoco.mjtGeom.mjGEOM_SPHERE for g in pads)
    z = {round(g.pos[2] - g.size[0], 9) for g in pads}
    assert len(z) == 1
    return np.array([*m.geom(f"{side}_foot_plate").pos[:2], z.pop()])


def test_golden_table_matches_python():
    """test_legodom.cpp's table is golden()'s, every 5th row, as float32."""
    m = re.search(r"// BEGIN GOLDEN TABLE.*?\n(.*?)// END GOLDEN TABLE", CPP, re.S)
    rows = [[float(v[:-1]) for v in re.findall(NUM, r)] for r in re.findall(r"^    \{(.*)\},$", m.group(1), re.M)]
    want = np.float32(L.golden()[4::5])
    assert len(rows) == len(want) == 20
    np.testing.assert_allclose(np.float32(rows), want, rtol=1e-6, atol=1e-9)


def test_golden_walk_lifts_both_feet_and_turns_through_pi():
    share = [r[3] for r in L.golden()]
    assert min(share) == 0.0 and max(share) == 1.0 and any(0.1 < s < 0.9 for s in share)
    yaw = [L.yaw_of(q) for _, q, _ in L.golden_inputs()]
    assert min(yaw) < -3 and max(yaw) > 3                               # through +-pi
    assert L.golden()[-1][2] == pytest.approx(99 * 0.008, abs=1e-9)     # and the pose's yaw does not notice


def test_header_constants_match_python():
    k = dict((n, float(v[:-1])) for n, v in re.findall(r"inline constexpr float (\w+) = (" + NUM + ")", HDR))
    assert k == dict(kHipY=L.HIP_Y, kYawRoll=L.YAW_ROLL, kRollPitch=L.ROLL_PITCH, kThigh=L.THIGH, kShin=L.SHIN,
                     kAnkleRoll=L.ANKLE_ROLL, kSoleX=L.SOLE[0], kSoleY=L.SOLE[1], kSoleZ=L.SOLE[2])
    cfg = re.search(r"struct Config \{(.*?)\n\};", HDR, re.S).group(1)
    c = dict((n, float(v[:-1])) for n, v in re.findall(r"float (\w+) = (" + NUM + ");", cfg))
    assert c == dict(flex=L.HIP_ROLL_FLEX, band_lo=L.BAND[0], band_hi=L.BAND[1], lift_lo=L.LIFT[0],
                     lift_hi=L.LIFT[1], min_span=L.MIN_SPAN)


def test_joint_order_is_the_bus_order():
    hdr = (ROOT / "firmware" / "components" / "obs" / "include" / "obs" / "bus_map.h").read_text()
    names = re.search(r"kBusJointNames\[[^\]]*\]\s*=\s*\{(.*?)\};", hdr, re.S).group(1)
    assert tuple(re.findall(r'"(\w+)"', names))[:12] == L.LEG


def test_a_lifted_foot_carries_nothing():
    """The knee folds the left leg 20 mm short and swings it forward: the torso must not follow it."""
    o = L.LegOdom(flex=0.0)
    q, z = [0.0] * 12, [0.0] * 12
    o.step(q, LEVEL, z)
    assert o.share == pytest.approx(0.5)
    lift = list(q)
    lift[5], lift[6], lift[7] = -0.45, -0.9, -0.45
    o.step(lift, LEVEL, z)
    assert o.share == 0.0
    at = o.pose()
    swing = list(lift)
    swing[5] -= 0.1
    assert o.step(swing, LEVEL, z) == pytest.approx(at, abs=1e-12)


@pytest.mark.parametrize("left, right, mm", [(-0.12, 0.20, 10), (-0.20, 0.12, 10), (-0.20, 0.25, -34)])
def test_soles_too_close_together_share_the_weight(left, right, mm):
    """Hip rolls that bring the soles under MIN_SPAN apart, or cross them: they do not say where the weight is, so
    half each. Without the rule the first two would be all on the right and all on the left foot."""
    o = L.LegOdom()
    q, z = [0.0] * 12, [0.0] * 12
    q[4], q[0] = left, right
    (a, b), _ = o.soles(q, LEVEL, z)
    assert 1e3 * (a[1] - b[1]) == pytest.approx(mm, abs=1) and abs(a[2] - b[2]) < L.LIFT[0]
    o.step(q, LEVEL, z)
    assert o.share == 0.5


@pytest.mark.parametrize("bad", [math.nan, math.inf])
@pytest.mark.parametrize("what, i", [(0, i) for i in range(12)] + [(1, i) for i in range(4)] + [(2, 0), (2, 4)])
def test_a_reading_that_is_not_a_number_holds_the_pose(what, i, bad):
    """For that tick only: the walk then ends where it would have ended had the tick been missing."""
    o, clean = L.LegOdom(), L.LegOdom()
    for k, row in enumerate(L.golden_inputs(12)):
        if k == 6:
            at = o.pose()
            row = [list(v) for v in row]
            row[what][i] = bad
            assert o.step(*row) == at
            continue
        o.step(*row)
        clean.step(*row)
    assert (*o.pose(), o.share) == (*clean.pose(), clean.share)
    assert abs(o.x) > 0.001


def test_goal_source_takes_the_pose():
    """link/sources.py's GoalSource steers on LegOdom.pose: at the goal it stands, short of it it walks."""
    import sources as S
    o = L.LegOdom()
    src = S.GoalSource((1.0, 0.0), o.pose)
    v, _, _, _ = src.poll(0.0)
    assert v > 0
    o.reset(1.0, 0.0, 0.0)
    assert src.poll(0.1)[:2] == (0.0, 0.0)


def test_a_recorded_walk():
    """A 9-step forward walk of the robot (2026-11-16, not among the runs the flex was fitted on), at 10 Hz: the net
    motion against the overhead tracker's, with the hip load and without it. It pins the sign and the size of the
    load term on real numbers; how good the odometry is comes from the 63 runs in the dated record, not from here."""
    d = json.loads((ROOT / "experiments" / "leg-odometry" / "data" / "r4_varM_fwd20.json").read_text())
    assert tuple(d["joints"]) == L.LEG
    t = np.array(d["t_ms"]) * 1e-3
    q, load = np.array(d["q_mrad"]) * 1e-3, np.array(d["load_permille"]) * 1e-3
    quat = np.array(d["quat_1e4"], float)
    quat /= np.linalg.norm(quat, axis=1, keepdims=True)

    def net(flex):
        o = L.LegOdom(flex=flex)
        P = np.array([o.step(*r) for r in zip(q.tolist(), quat.tolist(), load.tolist())])
        a, b = np.median(P[t <= d["rest_s"]], 0), np.median(P[t >= t[-1] - d["rest_s"]], 0)
        c, s = math.cos(a[2]), math.sin(a[2])
        dx, dy = b[:2] - a[:2]
        return 1e3 * (c * dx + s * dy), 1e3 * (-s * dx + c * dy), math.degrees(b[2] - a[2])
    x, y, yaw = d["tracker_net_mm_mm_deg"]
    assert x > 150
    e = net(L.HIP_ROLL_FLEX)
    print("net", e, "no flex", net(0.0), "tracker", (x, y, yaw))
    assert math.hypot(e[0] - x, e[1] - y) < 20 and abs(e[2] - yaw) < 2.5
    n = net(0.0)
    assert math.hypot(n[0] - x, n[1] - y) > 28
    w = net(-L.HIP_ROLL_FLEX)
    assert math.hypot(w[0] - x, w[1] - y) > 45
