"""The flail guard's stop grace (#266): the two Python mirrors of flailguard::Detector follow the firmware.

grade.py's FlailGuard is the grade's; experiments/policy/stop-pose-guard/stop_guard.py replays the guard and its walk
recovery exactly. The cases and times are firmware/host/test_flailguard.cpp testStopGrace's."""
import os
import re
import sys

import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
for p in ("experiments/policy/stop-pose-guard", "experiments/policy/shaper-train", "link", "sim"):
    sys.path.insert(0, os.path.join(ROOT, p))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import stop_guard as SG  # noqa: E402

WALK = 100      # ticks of walk before the stop: past the takeover ramp


def trace(coast_ms, from_ms, to_ms, deg=50.0, w=0.0, tilt=0.0, n=200):
    """testStopGrace's stopRun: the L knee `deg` off the stand from from_ms to to_ms after the command ended."""
    t = (np.arange(WALK + n) - WALK) * 20
    dev = np.zeros((len(t), 12))
    dev[(t >= from_ms) & (t < to_ms), 3] = -np.radians(deg)
    return dict(raw=np.zeros((len(t), 12)), dev=dev, stand=t >= 0, armed=np.arange(len(t)) >= 50,
                w=np.where(t >= 0, w, 0.0), tilt=np.where(t >= 0, tilt, 0.0), ph=np.minimum(t, coast_ms - 20) * 1e-3)


CASES = [  # grace ms, trace, (criterion, ms after the command ended) or None
    (0, (500, 80, 480), ("pose", 380)),
    (600, (500, 80, 480), None),
    (600, (500, 0, 9999), ("pose", 800)),
    (600, (99999, 0, 9999), ("pose", 900)),
    (600, (0, 0, 9999), ("pose", 300)),
    (0, (140, 1360, 9999, 90.0), ("pose", 1660)),
    (1000, (140, 1360, 9999, 90.0), ("pose", 1660)),
    (0, (1000, 0, 200, 50.0, 0.0, 25.0), ("tilt", 200)),
    (1000, (1000, 0, 200, 50.0, 0.0, 25.0), ("tilt", 200)),
]


@pytest.mark.parametrize("grace, args, want", CASES)
def test_the_replay_trips_when_the_firmware_does(grace, args, want):
    j = SG.judge(trace(*args), grace)
    assert (j[0][1], (j[0][0] - WALK) * 20) == want if want else j == []


def test_rate_and_chatter_do_not_wait():
    for kw in (dict(w=5.0), dict()):
        r = trace(1000, 0, 200, **kw)
        if not kw:
            r["raw"][WALK:] = 0.15 * (-1.0) ** np.arange(len(r["raw"]) - WALK)[:, None]
        a, b = SG.judge(r, 0)[0], SG.judge(r, 1000)[0]
        assert a == b and a[1] == ("rate" if kw else "chatter")


def test_a_tilt_trip_after_a_deferred_pose_holds():
    """Without the grace the pose trip recovers and the tilt trip after it holds; with it the tilt trip is the run's
    first, and must hold on the same tick. A tilt trip with no deferred pose recovers, as always."""
    r = trace(1000, 0, 500)
    r["tilt"][WALK + 25:] = 25.0
    off, on = SG.judge(r, 0), SG.judge(r, 1000)
    assert [x[1:] for x in off] == [("pose", "recover"), ("tilt", "HOLD")]
    assert on == [off[1]]
    r["dev"][:] = 0.0
    assert SG.judge(r, 1000)[0][1:] == ("tilt", "recover")
    src = open(os.path.join(ROOT, "firmware/main/ctrl_task.cpp")).read()
    assert re.search(r"trip == flailguard::Trip::kTilt && g_flail\.poseDeferred\(\);\s*"
                     r"if \(trip != flailguard::Trip::kNone && full && !second && g_walkrec\.onTrip\(\)\)", src)


@pytest.mark.parametrize("grace, args, want", [c for c in CASES if len(c[1]) < 5])
def test_grade_guard_has_the_same_grace(grace, args, want, monkeypatch):
    """grade.py's guard trips one tick before the firmware's (pose_ticks 15: it counts the first tick past the limit
    as 20 ms, the firmware as 0), the count every recorded grade was made with."""
    import grade as G
    r = trace(*args)
    monkeypatch.setenv("GRADE_POSE_GRACE_MS", str(grace))
    fg = G.FlailGuard(np.zeros(12))
    for i in range(len(r["w"])):
        fg(i, r["raw"][i], r["dev"][i], np.zeros(3), 0.0, bool(r["stand"][i]), bool(r["armed"][i]),
           coasting=i > 0 and r["ph"][i] != r["ph"][i - 1])
    if want is None:
        assert fg.trip is None
    else:
        assert fg.trip[0] == "pose" and round(fg.trip[1] * 1000) - WALK * 20 == want[1] - 20


def _both(r, grace):
    """(the grade's guard after a trace, the firmware replay's first event as (criterion, tick) or None)."""
    import grade as G
    fg = G.FlailGuard(np.zeros(12), grace)
    for i in range(len(r["w"])):
        fg(i, r["raw"][i], r["dev"][i], np.array([r["w"][i], 0.0, 0.0]), r["tilt"][i], bool(r["stand"][i]),
           bool(r["armed"][i]), coasting=i > 0 and r["ph"][i] != r["ph"][i - 1])
    j = SG.judge(r, grace)
    return fg, (j[0][1], j[0][0]) if j else None


@pytest.mark.parametrize("grace, args, want", CASES)
def test_the_grades_firmware_verdict_is_the_firmwares(grace, args, want):
    fg, fw = _both(trace(*args), grace)
    got = fg.trip_fw and (fg.trip_fw[0], round(fg.trip_fw[1] * 1000) - WALK * 20)
    assert got == want and (fw is None) == (want is None)


@pytest.mark.parametrize("w, want", [(2.5, None), (3.5, "walking"), (1.3, None)])
def test_a_walks_body_rate_is_judged_at_the_walking_limit(w, want):
    """2.5 rad/s for the whole walk: a trip in the grade's cells, none on the robot until 2 s after the walk ended."""
    r = trace(0, 0, 0, n=200)
    r["w"] = np.where(np.arange(len(r["w"])) < WALK, w, 0.0)
    fg, fw = _both(r, 0)
    assert (fg.trip is not None) == (w > 1.5)
    assert (fg.trip_fw is not None) == (want == "walking") == (fw is not None)
    r["w"][:] = w
    fg, fw = _both(r, 0)
    if w == 2.5:                                  # still turning when the walking limit runs out
        assert fg.trip_fw[:2] == ("rate", 0.02 * (WALK - 1 + 101)) and fw == ("rate", WALK - 1 + 101)


def test_a_dithering_stick_runs_out_of_grace():
    """One tick of walk in every 720 ms, the leg off the stand throughout: the second stop is judged."""
    r = trace(99999, 0, 9999, n=400)
    r["stand"] = np.arange(len(r["w"])) % 36 != 0
    r["dev"][:, 3] = np.radians(50.0)
    r["armed"][:] = True
    r["ph"] = np.arange(len(r["w"])) * 0.02
    fg, fw = _both(r, 600)
    assert fw[0] == "pose" and 36 < fw[1] < 72
    assert fg.trip_fw[0] == "pose" and round(fg.trip_fw[1] / 0.02) == fw[1]


def test_the_grades_firmware_verdict_on_random_traces():
    """300 random runs: same criterion on the same tick as the firmware's replay, with and without the stop grace."""
    rng = np.random.default_rng(266)
    seen = set()
    for k in range(300):
        n = 400
        lv = lambda hi, m: np.repeat(rng.uniform(0, hi, n // m + 1), m)[:n] * (rng.random() < 0.6)  # noqa: E731
        m = int(rng.choice([10, 80]))             # short pieces of walk and stand spend and earn the grace
        cmd = np.repeat(rng.random(n // m + 1) < 0.5, m)[:n]
        r = dict(raw=np.cumsum(rng.normal(0, rng.choice([0.01, 0.01, 0.25]), (n, 12)), axis=0), w=lv(4.0, 20), tilt=lv(26.0, 9),
                 dev=np.radians(lv(24.0, 12))[:, None] * np.ones((1, 12)), stand=~cmd, armed=np.arange(n) >= 50,
                 ph=np.floor(np.arange(n) / rng.integers(1, 3)))
        fg, fw = _both(r, int(rng.choice([0, 600])))
        got = fg.trip_fw and (fg.trip_fw[0], round(fg.trip_fw[1] / 0.02))
        assert got == fw, k
        seen.add(fw and fw[0])
    assert seen == {None, "pose", "rate", "tilt", "chatter"}


def test_the_table_shows_both_counts():
    import grade as G
    e = [dict(variant="a", probe=p, seed=i, fell=False, trip=("rate", 1.0, 2.0) if i < 3 else None, trips_by={},
              peak_rate=2.0, trip_fw=("rate", 1.0, 3.1) if i < 1 else None) for p in ("stand", "walk") for i in range(4)]
    rows = G.summarize(e, ["a"], ["stand", "walk"])
    assert (rows[0]["walk"]["trips"], rows[0]["walk"]["trips_fw"]) == (3, 1)
    assert "| a | 1/3 [rate 1] | 1/3 [rate 1] |" in G.table(rows, ["stand", "walk"])
    for x in e:
        del x["trip_fw"]                          # an older grade's episodes: no second table
    assert "own flail guard" not in G.table(G.summarize(e, ["a"], ["stand", "walk"]), ["stand", "walk"])


def test_off_everywhere_until_somebody_sets_it(monkeypatch):
    import grade as G
    monkeypatch.delenv("GRADE_POSE_GRACE_MS", raising=False)
    assert G.FlailGuard(np.zeros(12)).grace_ticks == 0
    h = open(os.path.join(ROOT, "firmware/components/flailguard/include/flailguard/flailguard.h")).read()
    assert "uint32_t pose_grace_ms = 0;" in h and "kPoseGraceMaxMs = 1000;" in h
    assert "g_flail_stop_grace_ms{0};" in open(os.path.join(ROOT, "firmware/main/app_main.cpp")).read()


def test_the_limits_are_the_firmwares():
    """kLimits, which both mirrors write out."""
    import grade as G
    h = open(os.path.join(ROOT, "firmware/components/flailguard/include/flailguard/flailguard.h")).read()
    assert "constexpr Limits kLimits = {300u, 1.5f, 0.2f, 20.0f, 200u, 7.0f, 0.1f, kCritAll};" in h
    assert "float rate_walk_rad_s = 3.0f;" in h
    f = G.FG
    assert (f["rate"], f["rate_tau"], f["tilt"], f["chatter"], f["chatter_tau"], f["pose_deg"]) == (
        1.5, 0.2, 20.0, 7.0, 0.1, 15.0)
    assert "uint32_t recent_ms = 2000;" in h
    assert G.FG_FW == dict(rate_walk=3.0, recent_ticks=2000 // 20, tilt_ticks=200 // 20 + 1, pose_ticks=300 // 20 + 1)
