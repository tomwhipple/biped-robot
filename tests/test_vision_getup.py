"""tools/vision/getup_score.py and the v9 tag mounts, on synthetic data only: MuJoCo (CPU) rollouts of
the v9 forward get-up reference (whole, cut short, pushed over), their poses thinned by which tags a
camera could see, and drawn tag images through the real detector. No camera file is read."""
import csv
import json
import os
import subprocess
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "tools", "vision"), ROOT]

import cv2  # noqa: E402
import getup_render  # noqa: E402
import getup_score as GS  # noqa: E402
import getup_synth  # noqa: E402
import posedata as PD  # noqa: E402
import tag_visibility as V  # noqa: E402
import vgeom as G  # noqa: E402

pytestmark = pytest.mark.xdist_group("vision_getup")      # one worker: the rollouts are shared


@pytest.fixture(scope="module")
def poser():
    return V.Poser()


@pytest.fixture(scope="module")
def rollouts():
    cases = dict(supine={}, prone=dict(start="prone"), cut_roll=dict(cut_s=5.0), cut_dog=dict(cut_s=25.0),
                 pushed_rising=dict(push=(45.0, (-0.8, 0, 0), (0, -10.0, 0))),
                 pushed_standing=dict(push=(55.0, (0, 0.3, 0), (-4.0, 0, 0))))
    cache = {}

    def get(name):
        if name not in cache:
            cache[name] = getup_synth.rollout(**cases[name])
        return cache[name]
    return get


def run(rollouts, poser, name, **kw):
    t, q = rollouts(name)
    samples, frames = getup_synth.observe(t, q, poser=poser, start="prone" if name == "prone" else "supine", **kw)
    return GS.score(samples, frames)


def seen(rep):
    return [p["phase"] for p in rep["phases"] if p["status"] == "seen"]


def test_v9_config_leaves_v8_alone():
    v8, v9 = G.load_config(), G.load_config(body="v9")
    assert sorted(v8["robot"]["tags"]) == ["11", "12"] and v8["robot"]["tags"]["12"]["center"] == [0.0, 0.0, 45.0]
    assert "free_attitude" not in v8
    assert sorted(v9["robot"]["tags"]) == ["10", "11", "12", "15", "16", "17", "18"]
    assert v9["free_attitude"] and v9["stand_height_mm"] == 391.5


def test_the_lab_tags_file_matches_the_mounts():
    with open(os.path.join(ROOT, "tools", "vision", "lab-tags-v9.json")) as f:
        lab = json.load(f)["robots"]["biped"]["tags"]
    want = G.load_config(body="v9")["robot"]["tags"]
    assert sorted(lab) == sorted(want)
    for i, e in lab.items():
        assert all(e[k] == want[i][k] for k in ("size", "center", "normal", "up")) and e["measured"] is False


def test_config_file_names_the_body_and_overrides_a_mount(tmp_path):
    p = tmp_path / "v.json"
    p.write_text(json.dumps({"body": "v9", "robot": {"tags": {"11": {"center": [-63, 0, 31], "normal": [-1, 0, 0],
                                                                   "up": [0, 0, 1], "size": 40}}}}))
    cfg = G.load_config(str(p))
    assert cfg["body"] == "v9" and cfg["robot"]["tags"]["11"]["center"] == [-63, 0, 31]


def test_stand_height_is_the_plants(poser):
    t, q = np.zeros(1), np.zeros((1, poser.m.nq))
    poser.pose(poser.m.qpos0)
    assert abs(poser.torso()[1][2] - G.load_config(body="v9")["stand_height_mm"]) < 2


@pytest.mark.parametrize("ref", ["supine", "prone"])
def test_the_proposed_tags_cover_the_whole_get_up(poser, ref):
    tags = G.load_config(body="v9")["robot"]["tags"]
    res = V.visibility(tags, getup_synth.REF.format(ref), cameras=("emeet_high",), azimuths=(0, 45), poser=poser)
    for key, (phases, vis) in res.items():
        cov = V.coverage(phases, vis, tags)
        assert min(cov.values()) > 0.95, (key, cov)


@pytest.mark.parametrize("start", ["supine", "prone"])
def test_a_whole_get_up_stands(rollouts, poser, start):
    rep = run(rollouts, poser, start)
    assert rep["start_posture"] == start and rep["stood"] is True and rep["held_3s"] is True
    assert rep["fell_at_s"] is None and rep["failed_at"] is None
    assert rep["final"]["height_of_standing"] > 0.97 and rep["final"]["tilt_deg"] < 10
    assert 140 < rep["peak_tilt_deg"] < 165                                   # the head-down pike
    assert 30 < rep["time_to_stand"]["from_motion_onset_s"] < 55
    want = ["roll_to_prone", "pike", "down_dog", "rock_back", "rise", "stand", "hold"]
    assert seen(rep) == want[1 if start == "prone" else 0:]
    assert rep["dropouts"]["coverage"] > 0.8 and rep["walk"] is None


def test_cut_at_the_roll_it_did_not_stand(rollouts, poser):
    rep = run(rollouts, poser, "cut_roll")
    assert rep["stood"] is False and rep["held_3s"] is False and seen(rep) == []
    assert rep["failed_at"]["did_not_reach"] == "roll_to_prone" and rep["failed_at"]["certain"]


def test_cut_in_down_dog(rollouts, poser):
    rep = run(rollouts, poser, "cut_dog")
    assert rep["stood"] is False and seen(rep)[-1] == "down_dog"
    assert rep["failed_at"]["did_not_reach"] == "rock_back" and rep["failed_at"]["certain"]


def test_hidden_tags_make_the_answer_unknown_and_say_so(rollouts, poser):
    """The same attempt from a camera behind the robot, which loses it half way."""
    rep = run(rollouts, poser, "cut_dog", azimuth=180.0)
    assert rep["stood"] is None and rep["held_3s"] is None and not rep["failed_at"]["certain"]
    assert rep["dropouts"]["longest_gap_s"] > 3 and any("not seen" in n for n in rep["notes"])


def test_pushed_over_in_the_rise(rollouts, poser):
    rep = run(rollouts, poser, "pushed_rising")
    assert rep["stood"] is False and rep["held_3s"] is False
    assert rep["failed_at"]["last_phase"] == "rock_back" and rep["failed_at"]["did_not_reach"] == "rise"


def test_pushed_over_after_standing(rollouts, poser):
    rep = run(rollouts, poser, "pushed_standing")
    assert rep["held_3s"] is True and 55.0 < rep["fell_at_s"] < 57.5
    assert rep["final"]["posture"] == "fallen" and rep["final"]["height_of_standing"] < 0.7


def series(t, z=391.0, tilt=0.0, xy=(0.0, 0.0), heading=0.0):
    R = G.board_R_from_euler(heading, tilt, 0)
    return dict(t=t, pos=np.array([*xy, z], float), R=R, tags=[10], ambiguous=False)


def test_a_dropout_during_the_hold_is_unknown_not_yes():
    frames = [i / 10 for i in range(100)]
    lying = [series(t, z=80, tilt=-90) for t in frames if t < 2]
    up = [series(t) for t in frames if 3 <= t < 4.5]            # 1.5 s of standing, then nothing
    rep = GS.score(lying + up, frames)
    assert rep["stood"] is True and rep["held_3s"] is None
    assert any("last" in n for n in rep["notes"])
    rep = GS.score(lying + up + [series(t, z=150, tilt=80) for t in frames if t >= 4.5], frames)
    assert rep["held_3s"] is False and rep["fell_at_s"] is not None
    assert "cannot score" in GS.text(GS.score([], frames))


@pytest.mark.parametrize("end_z, tilt, code", [(391.0, 0.0, 0), (80.0, -90.0, 1)])
def test_the_command_line_on_a_tracker_log(tmp_path, capsys, end_z, tilt, code):
    rows = []
    for i in range(80):
        lying = i < 20
        rows.append(dict(t=i / 10, stale=False, x_mm=400.0, y_mm=600.0, z_mm=80.0 if lying else end_z, used_tags=[11],
                         R=G.board_R_from_euler(0, -90.0 if lying else tilt, 0).tolist()))
    log, out = tmp_path / "track.jsonl", tmp_path / "score.json"
    log.write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert GS.main([str(log), "--json", str(out)]) == code
    rep = json.loads(out.read_text())
    assert rep["body"] == "v9" and rep["start_posture"] == "supine" and rep["held_3s"] is (code == 0)
    assert "stood: " in capsys.readouterr().out
    assert GS.main([str(tmp_path / "missing.jsonl")]) == 2


def test_walk_summary():
    frames = [i / 10 for i in range(200)]
    s = []
    for t in frames:
        d = min(max(t - 3, 0) * 40, 400)                       # 3 s still, 400 mm along +y, then still
        sway = 60 * np.sin(2 * np.pi * t) if 3 < t < 13 else 0
        s.append(series(t, xy=(100 + sway, 100 + d), heading=min(max(t - 3, 0), 10.0)))
    w = GS.score(s, frames)["walk"]
    assert abs(w["distance_mm"] - 400) < 25 and abs(w["heading_drift_deg"] - 10) < 1 and w["falls"] == 0
    assert 380 < w["path_mm"] < 600


# ---- drawn tags through the real detector and tracker ---------------------------------------------
@pytest.fixture(scope="module")
def drawn(rollouts, poser):
    t, q = rollouts("supine")
    return getup_render.track(t, q, fps=1 / 4.5, poser=poser)      # 13 frames across the get-up


def test_tracker_follows_the_get_up_from_images(drawn):
    rows, truth = drawn
    samples, frames = PD.from_track_rows(rows)
    assert len(samples) >= len(frames) - 1
    true = {t: (p, R) for t, p, R in truth}
    good = [s for s in samples if not s["ambiguous"]]
    assert len(good) >= 0.7 * len(frames)
    for s in good:                                              # lying, head-down and standing alike
        p, R = true[s["t"]]
        assert abs(s["pos"][2] - p[2]) < 8 and np.linalg.norm(s["pos"] - p) < 15, s["t"]
        assert GS._angle(R, s["R"]) < 4, s["t"]


def test_a_lab_session_is_scored_from_its_video(drawn, tmp_path, monkeypatch):
    """The logger's file layout (video/lab-emeet-1.mjpg + .frames.csv), filled with drawn frames of a
    standing robot."""
    cfg = getup_render.config()
    tags = getup_render.vsynth.scene_tags(cfg, G.board_R_from_euler(150, 0, 0), [406, 650, 391.5], robot_ids=[10, 16, 18])
    R_cb, t_cb = getup_render.vsynth.look_at(getup_render.CAM, [406, 620, 100])
    img = getup_render.vsynth.render(tags, G.make_K(getup_render.F, getup_render.SIZE), R_cb, t_cb,
                                     getup_render.SIZE, floor=170, ss=2)
    jpg = cv2.imencode(".jpg", img)[1].tobytes()
    video = tmp_path / "video"
    video.mkdir()
    with open(video / "lab-emeet-1.mjpg", "wb") as v, open(video / "lab-emeet-1.frames.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["index", "capture_ns", "rx_ns", "offset", "length"])
        for i in range(6):
            w.writerow([i, int(1.8e18) + i * 200_000_000, 0, v.tell(), len(jpg)])
            v.write(jpg)
    monkeypatch.setenv("HOME", str(tmp_path))                  # no lab camera calibration
    samples, frames, cal = PD.track_session_video(str(tmp_path), G.load_config(body="v9"))
    assert len(frames) == 6 and len(samples) == 6 and cal["located_by"].startswith("board tags")
    assert abs(samples[-1]["pos"][2] - 391.5) < 30 and samples[-1]["R"][2, 2] > 0.99


def test_lab_pose_stream_is_read_through_robo_control(tmp_path):
    rc = PD.robo_control_dir()
    if rc is None or not os.path.exists(os.path.join(rc, "build", "gen", "py", "robo_v1_pb2.py")):
        pytest.skip("no robo-control checkout with generated messages on this machine")
    make = ("import sys; sys.path[:0] = [sys.argv[1], sys.argv[1] + '/build/gen/py']\n"
            "from robo.logger import synth\n"
            "print(synth.write_demo_session(sys.argv[2], robot='biped', lab=True))")
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    out = subprocess.run([os.path.join(rc, ".venv", "bin", "python"), "-c", make, rc, str(tmp_path)],
                         capture_output=True, text=True, env=env, check=True)
    session = out.stdout.strip().splitlines()[-1]
    samples, frames = PD.lab_pose_stream(session)
    assert samples and len(frames) > len(samples)               # the synthetic camera loses its reference for a while
    assert abs(np.linalg.det(samples[0]["R"]) - 1) < 1e-6
    rep = GS.score(samples, frames)
    assert rep["dropouts"]["coverage"] < 1 and rep["stood"] is not True
