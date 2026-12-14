"""tools/getup_track.py (#84 step 1): the supine get-up reference as a firmware track program.

  * the frames are the firmware's own format, and the firmware's gaitplay::Track (libctrl_sil, the
    `track add` parser included) plays exactly what the host predicts, within the tolerance of the
    reference at every 20 ms tick, holding the last frame after the end;
  * the whole get-up fits the 128-frame queue (no streaming: link loss cannot starve it), every
    frame gap fits the 12-bit ms field, each motion ends on a kStepEnd frame and `track stop` mid-motion
    finishes that motion and holds its end pose;
  * goals are clamped to mech_envelope.h before they become ticks, and reported;
  * an unfitted leg is refused;
  * the arm channel (#84 step 2, `--arms`): 54-digit frames carrying the 4 arm goals, refused while an arm
    is NOT FITTED or the reference runs off an arm's encoder (the shoulders' +180 needs the re-centred
    shoulder); the firmware plays the arms within --arm-tol-deg and the legs within their tolerance; the
    leg-only output is unchanged by the arm channel; the arm start (overhead) is flagged as a lead-in the
    firmware refuses from the folded home.

The firmware-side tests skip (with the reason) when libctrl_sil is not built; the pre-push hook builds
it before pytest (`make sil-lib`).
"""
import ast
import os
import re
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))

import bus_cal as BC  # noqa: E402
import getup_track as GT  # noqa: E402

needs_lib = pytest.mark.skipif(not os.path.exists(GT.SIL_LIB), reason="libctrl_sil not built (make sil-lib)")


@pytest.fixture(scope="module")
def ref():
    return GT.load_ref()


@pytest.fixture(scope="module")
def prog(ref):
    return GT.build(ref, GT.dry_cal())


def _all_fitted():
    rows = []
    for name, sid, _ in BC.BUS:
        z, d = GT.DRY_LEGS.get(name, (2048, 1))
        rows.append(f"  {name:12s} id {sid:2d}  zero {z}  dir {d:+d}  fitted")
    return BC.parse_cal_show("\n".join(rows) + "\nloaded from NVS at boot\n")


def test_dry_legs_are_the_sil_gait_rows():
    src = open(os.path.join(ROOT, "experiments", "roll-balance", "sil_gait.py")).read()
    m = re.search(r"^CAL = (\{.*?\})\n", src, re.S | re.M)
    assert ast.literal_eval(m.group(1)) == GT.DRY_LEGS


def test_envelope_rows():
    env = GT.read_envelope()
    assert len(env) == 17
    assert env["L_hip_pitch"] == (-120.0, 90.0) and env["R_knee"] == (-130.0, 5.0)
    assert env["L_elbow"] == (-100.0, 79.0) and env["R_shoulder"] == (-360.0, 360.0)


def test_frame_format_matches_the_firmware_layout():
    h = GT.hex_frame(0x7bc, GT.STEP_END, list(range(100, 112)))
    assert len(h) == 42 and h[:6] == "7bc002"
    assert [int(h[6 + 3 * j:9 + 3 * j], 16) for j in range(12)] == list(range(100, 112))
    with pytest.raises(ValueError):
        GT.hex_frame(4096, 0, [2048] * 12)


def test_the_whole_getup_fits_the_queue(prog, ref):
    fr = prog["frames"]
    assert len(fr) <= GT.CAP
    assert fr[0][0] == 0 and fr[-1][0] == ref["t_ms"][-1]
    assert all(0 < b[0] - a[0] <= GT.MAX_DT_MS for a, b in zip(fr, fr[1:]))
    assert prog["fit_err_ticks"] <= GT.TOL_DEG * 4096 / 360
    ends = {int(prog["t_ms"][e]) for e in prog["ends"]}
    assert {t for t, f, _ in fr if f & GT.STEP_END} == ends
    assert len(ends) == len(ref["motions"]) and fr[-1][1] & GT.STEP_END
    lines = GT.session(prog)
    assert lines[0] == "track clear" and lines[-1] == f"track play {GT.LEAD_MS} notrim"
    adds = [ln for ln in lines if ln.startswith("track add ")]
    assert sum(len(ln.split()) - 2 for ln in adds) == len(fr)
    assert all(len(ln.split()) - 2 <= GT.PER_LINE and len(ln) <= 192 for ln in adds)


def test_the_tuck_sits_on_the_envelope_and_nothing_is_clamped(prog):
    # the reference's tuck is hip -120 / knee -130: the leg rows' own limits, inside by rounding only
    assert prog["clamps"] == [] and prog["fw_clamped"] == []
    for j in (GT.LEGS.index("L_hip_pitch"), GT.LEGS.index("R_knee")):
        lo, hi = prog["tick_bounds"][j]
        assert min(abs(prog["ticks"][:, j].min() - lo), abs(prog["ticks"][:, j].max() - hi)) <= 1


def test_goals_past_the_envelope_are_clamped_and_reported(ref):
    deep = dict(ref, q=dict(ref["q"]))
    deep["q"]["L_hip_pitch"] = ref["q"]["L_hip_pitch"] * 1.1          # the tuck to -132
    p = GT.build(deep, GT.dry_cal())
    (c,) = [c for c in p["clamps"] if c["joint"] == "L_hip_pitch"]
    assert c["limit_deg"] == -120.0 and c["worst_deg"] == pytest.approx(12.0, abs=0.01)
    lo, hi = p["tick_bounds"][GT.LEGS.index("L_hip_pitch")]
    assert all(lo <= f[2][GT.LEGS.index("L_hip_pitch")] <= hi for f in p["frames"])
    assert p["fw_clamped"] == []


def _arm_cal(recentred=True):
    """every joint fitted; the shoulders re-centred (the encoder's middle at plant +82.5: it reaches -97.5 ..
    +262.4) or as mounted (home -15 at tick 2048: -195 .. +165); the elbows' middle at plant -10"""
    rows = []
    for name, sid, _ in BC.BUS:
        z, d = GT.DRY_LEGS.get(name, (2048, 1))
        if name.endswith("shoulder"):
            z = 2048 - round((82.5 if recentred else -15.0) * 4096 / 360)
        elif name.endswith("elbow"):
            z = 2048 + round(10.0 * 4096 / 360)
        rows.append(f"  {name:12s} id {sid:2d}  zero {z}  dir {d:+d}  {'NOT FITTED' if name == 'neck_yaw' else 'fitted'}")
    return BC.parse_cal_show("\n".join(rows) + "\nloaded from NVS at boot\n")


@pytest.fixture(scope="module")
def arm_prog(ref):
    return GT.build(ref, _arm_cal(), arms=True)


def test_arms_and_unfitted_legs_are_refused(ref, tmp_path):
    with pytest.raises(GT.Refused, match="NOT FITTED.*#368"):
        GT.build(ref, GT.dry_cal(), arms=True)
    one = _arm_cal()
    one.joints[BC.BUS_NAMES.index("L_elbow")] = BC.BusJoint(**dict(vars(one.by_name("L_elbow")), fitted=False))
    with pytest.raises(GT.Refused, match="^L_elbow NOT FITTED"):
        GT.build(ref, one, arms=True)
    # as mounted, the shoulder's encoder ends at +165: the +180 fold-up is refused, with the reason
    with pytest.raises(GT.Refused, match="R_shoulder.*0.0 .. 180.0 deg runs off the encoder.*re-centred"):
        GT.build(ref, _arm_cal(recentred=False), arms=True)
    cal = GT.dry_cal()
    cal.joints[BC.BUS_NAMES.index("R_knee")] = BC.BusJoint(**dict(vars(cal.by_name("R_knee")), fitted=False))
    with pytest.raises(GT.Refused, match="R_knee is NOT FITTED"):
        GT.build(ref, cal)
    assert GT.main(["--arms", "--out", os.devnull]) == 2


def test_one_motion_starts_at_the_previous_end(ref):
    p = GT.build(ref, GT.dry_cal(), motion="tuck")
    labels = [m[0] for m in ref["motions"]]
    brace_end = ref["motions"][labels.index("brace")][2]
    assert p["frames"][0][2] == [int(x) for x in GT.build(ref, GT.dry_cal())["ticks"][brace_end]]
    assert p["labels"] == ["tuck"] and p["frames"][-1][1] & GT.STEP_END
    assert GT.build(ref, GT.dry_cal(), motion="tuck..push")["labels"] == ["tuck", "push"]
    for bad in ("nope", "push..tuck"):
        with pytest.raises(GT.Refused):
            GT.build(ref, GT.dry_cal(), motion=bad)


def test_with_the_robots_calibration(tmp_path, ref):
    f = tmp_path / "cal.txt"
    rows = []
    for name, sid, _ in BC.BUS:
        z, d = GT.DRY_LEGS.get(name, (2048, 1))
        rows.append(f"  {name:12s} id {sid:2d}  zero {z + 7}  dir {d:+d}  {'fitted' if name in GT.DRY_LEGS else 'NOT FITTED'}")
    f.write_text("\n".join(rows) + "\nloaded from NVS at boot\n")
    out = tmp_path / "s.trk"
    assert GT.main(["--cal-show", str(f), "--motion", "tuck", "--out", str(out)]) == 0
    first = out.read_text().splitlines()[1].split()[2]
    p = GT.build(ref, GT.dry_cal(), motion="tuck")
    assert [int(first[6 + 3 * j:9 + 3 * j], 16) for j in range(12)] == [x + 7 for x in p["frames"][0][2]]


@needs_lib
def test_the_firmware_plays_what_the_host_predicts(prog):
    t, q, done = GT.play_firmware(prog)
    n = len(prog["t_ms"])
    pred = GT.catmull_play([f[0] for f in prog["frames"]], [f[2] for f in prog["frames"]], prog["t_ms"])
    assert np.array_equal(q[:n], pred)
    c = GT.compare(prog, t, q, GT.dry_cal())
    assert c["max_deg"] <= GT.TOL_DEG and c["lag_ms"] == 0 and c["after_end_holds"]
    assert max(c["motion_end_err_deg"]) == 0.0
    assert done[n - 1:].all() and not done[: n - 2].any()


@needs_lib
def test_stop_finishes_the_motion_and_holds_its_end(prog, ref):
    labels = [m[0] for m in ref["motions"]]
    i0, i1 = ref["motions"][labels.index("tuck")][1:]
    t_mid = int(ref["t_ms"][(i0 + i1) // 2]) // 20 * 20
    t, q, done = GT.play_firmware(prog, stop_at_ms=t_mid)
    end = int(ref["t_ms"][i1])
    k_end = int(np.searchsorted(t, end))
    _, full_q, _ = GT.play_firmware(prog)
    assert np.array_equal(q[:k_end + 1], full_q[:k_end + 1])          # the tuck plays on to its end ...
    assert (q[k_end:] == prog["ticks"][i1]).all() and done[k_end:].all()   # ... and holds the tuck pose


def test_a_leg_row_off_the_encoder_is_refused(ref):
    cal = GT.dry_cal()
    j = cal.by_name("L_hip_pitch")
    cal.joints[j.bus_index] = BC.BusJoint(**dict(vars(j), zero_steps=1200))     # -120 deg = 1200 - 1365 < 0
    with pytest.raises(GT.Refused, match="L_hip_pitch.*runs off the encoder"):
        GT.build(ref, cal)


def test_the_shoulders_encoder_ends_short_of_the_fold_up(prog):
    # servo-map.md 3.2: with home (-15 deg) at tick 2048 the shoulder's encoder ends at plant +165
    for a in ("R_shoulder", "L_shoulder"):
        lo, hi = prog["arms_reach"][a]
        assert lo == pytest.approx(-195.0, abs=0.1) and hi == pytest.approx(164.9, abs=0.1)
        assert prog["arms_ref"][a][1] == 180.0 > hi
    assert prog["arms_ref"]["L_elbow"] == (-60.0, 0.0)


@needs_lib
def test_holds_play_flat(prog, ref):
    # the crouch hold (the balance-critical pose) and every other hold play exactly the reference's goals
    t, q, _ = GT.play_firmware(prog)
    labels = [m[0] for m in ref["motions"]]
    i0, i1 = ref["motions"][labels.index("crouch hold")][1:]
    assert np.array_equal(q[i0:i1 + 1], prog["ticks"][i0:i1 + 1])
    for k in GT.hold_knots(prog["ticks"]):
        assert k in prog["knots"]


# ------------------------------------------------------------------ the arm channel (#84 step 2)
def test_arm_frames_are_54_digits_legs_then_arms(arm_prog):
    q = list(range(100, 116))
    h = GT.hex_frame(0x7bc, GT.STEP_END, q)
    assert len(h) == 54 and h[:42] == GT.hex_frame(0x7bc, GT.STEP_END, q[:12])
    assert [int(h[42 + 3 * j:45 + 3 * j], 16) for j in range(4)] == q[12:]
    with pytest.raises(ValueError):
        GT.hex_frame(0, 0, [2048] * 13)
    assert arm_prog["joints"] == GT.LEGS + GT.ARMS
    assert GT.ARMS == ("R_shoulder", "R_elbow", "L_shoulder", "L_elbow")      # gaitplay::kArmJointNames
    hx = GT.frame_hexes(arm_prog)
    assert all(len(x) == 54 for x in hx)
    lines = GT.session(arm_prog)
    adds = [ln for ln in lines if ln.startswith("track add ")]
    assert all(len(ln.split()) - 2 <= GT.PER_LINE_ARMS and len(ln) <= 192 for ln in adds)
    assert sum(len(ln.split()) - 2 for ln in adds) == len(arm_prog["frames"])
    assert lines[-1] == f"track play {GT.LEAD_MS} notrim"          # never `armlead`


def test_the_whole_getup_with_arms_fits_the_queue(arm_prog, ref):
    fr = arm_prog["frames"]
    assert len(fr) <= GT.CAP and fr[-1][0] == ref["t_ms"][-1]
    assert arm_prog["fit_err_ticks"] <= GT.TOL_DEG_ARMS_LEGS * 4096 / 360
    assert arm_prog["arm_fit_err_ticks"] <= GT.ARM_TOL_DEG * 4096 / 360
    assert arm_prog["clamps"] == [] and arm_prog["fw_clamped"] == []
    for k in GT.hold_knots(arm_prog["ticks"][:, :12]):          # the legs' holds still play flat
        assert k in arm_prog["knots"]


def test_the_leg_program_is_unchanged_by_the_arm_channel(ref, prog):
    # the same legs-only session with the arms fitted (and re-centred) as with them NOT FITTED
    assert GT.build(ref, _arm_cal())["frames"] == prog["frames"]
    assert all(len(h) == 42 for h in GT.frame_hexes(prog))


def test_arm_goals_past_the_envelope_are_clamped_and_reported(ref):
    deep = dict(ref, q=dict(ref["q"]))
    deep["q"]["R_elbow"] = ref["q"]["R_elbow"] * 2.0           # -60 -> -120, past the fold stop at -100
    p = GT.build(deep, _arm_cal(), arms=True)
    (c,) = [c for c in p["clamps"] if c["joint"] == "R_elbow"]
    assert c["limit_deg"] == -100.0 and c["worst_deg"] == pytest.approx(20.0, abs=0.01)
    j = p["joints"].index("R_elbow")
    lo, hi = p["tick_bounds"][j]
    assert all(lo <= f[2][j] <= hi for f in p["frames"]) and p["fw_clamped"] == []


def test_the_arm_start_is_flagged_as_a_refused_lead_in(arm_prog, tmp_path):
    st = arm_prog["arm_start"]
    for a in ("R_shoulder", "L_shoulder"):
        assert st[a]["first_deg"] == 180.0 and st[a]["home_deg"] == -15.0
        assert st[a]["through_plus90"] and st[a]["refused_from_home"]
    assert not st["R_elbow"]["through_plus90"] and st["R_elbow"]["refused_from_home"]
    # the firmware's lead-in limit is the tool's
    src = open(os.path.join(ROOT, "firmware", "main", "cli.cpp")).read()
    ticks = int(re.search(r"kTrackArmLeadTicks = (\d+);", src).group(1))
    assert ticks == round(GT.ARM_LEAD_MAX_DEG * 4096 / 360)
    f = tmp_path / "cal.txt"
    c = _arm_cal()
    f.write_text("\n".join(f"  {j.name:12s} id {j.servo_id:2d}  zero {j.zero_steps}  dir {j.direction:+d}  "
                           f"{'fitted' if j.fitted else 'NOT FITTED'}" for j in c.joints) + "\nloaded from NVS at boot\n")
    rep = tmp_path / "r.json"
    assert GT.main(["--arms", "--cal-show", str(f), "--out", str(tmp_path / "s.trk"), "--json", str(rep)]) == 0
    import json
    r = json.loads(rep.read_text())
    assert r["arm_start"]["L_shoulder"]["through_plus90"] and r["frames"] <= GT.CAP


@needs_lib
def test_the_firmware_plays_the_arms(arm_prog):
    t, q, done = GT.play_firmware(arm_prog)
    n = len(arm_prog["t_ms"])
    assert q.shape[1] == 16
    pred = GT.catmull_play([f[0] for f in arm_prog["frames"]], [f[2] for f in arm_prog["frames"]], arm_prog["t_ms"])
    assert np.array_equal(q[:n], pred)                      # bit for bit what the host predicts, arms included
    dpt = 360.0 / 4096.0
    err = np.abs(q[:n] - arm_prog["ticks"]) * dpt
    assert err[:, :12].max() <= GT.TOL_DEG_ARMS_LEGS
    assert err[:, 12:].max() <= GT.ARM_TOL_DEG               # the arms within 2 deg of the reference
    assert np.sqrt((err[:, 12:] ** 2).mean()) < 0.25
    assert np.all(q[n:] == q[n - 1]) and done[n - 1:].all()


@needs_lib
def test_the_firmware_refuses_a_mixed_track(arm_prog, prog):
    L = GT.sil_lib()
    g = L.sil_gait_new(0.25, 1.0, 15.0, 14.0, 0.6, 15.0)
    try:
        a, b = GT.frame_hexes(arm_prog)[:2]
        assert L.sil_gait_add(g, a.encode()) == 0
        assert L.sil_gait_add(g, GT.frame_hexes(prog)[1].encode()) == -3      # a leg frame on an arm track
        assert L.sil_gait_add(g, b.encode()) == 0
        assert L.sil_gait_add(g, b[:53].encode()) == -1                       # 53 digits: malformed
        assert L.sil_gait_is_arms(g) == 1
    finally:
        L.sil_gait_free(g)
