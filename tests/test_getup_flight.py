"""tools/getup_flight.py: a get-up's flight record read back (#370).

The guard it replays is held against the firmware's own getup::Player, compiled here from
firmware/components/getup and run on the same numbers the record carries: random drifts of the torso and the joints,
lost replies, lost attitude, every rule. The angle agrees to TOL_DEG on every tick, and the count of joints, the
tick it stops or stands and the rule agree exactly. Get-ups flown on the plant: sim/sil/test_getup_flight_sil.py."""
import ctypes
import os
import re
import shutil
import subprocess
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import flight_reader as R  # noqa: E402
import getup_flight as GF  # noqa: E402

F = R.F
TOL_DEG = 0.01
LIMITS = GF.guard_limits()
POLICY = [b for b in range(17) if F.BUS_JOINT_NAMES[b] != "neck_yaw"]
EVENTS = {0: None, 1: "stood", 2: "off_reference", 3: "not_up", 4: "not_following"}

SHIM = r"""
#include "getup/getup.h"
static getup::Player p;
static getup::Reference r;
extern "C" void setup(int frames, const float* g, int prone, int stand) {
    r = getup::Reference();
    r.frames = frames; r.joints = 16; r.q = g; r.gravity = g; r.prone_start = prone; r.stand_from = stand;
}
extern "C" int begin(const float* quat) { return static_cast<int>(p.begin(r, quat)); }
// ctrl_task getupGuard: the attitude, then the joints
extern "C" int judge(int valid, const float* quat, const float* goal, const float* q, const bool* fresh, float* out) {
    getup::Event e = p.sense(valid != 0, quat, 20);
    if (e == getup::Event::kNone) { e = p.track(goal, q, fresh, 20); out[1] = static_cast<float>(p.jointsOff()); }
    out[0] = p.offDeg();
    return static_cast<int>(e);
}
extern "C" float phase() { return p.phase(); }
extern "C" void advance() { p.advance(); }
"""


@pytest.fixture(scope="module")
def player(tmp_path_factory):
    if shutil.which("g++") is None:
        pytest.skip("no g++: the firmware's guard is not compiled")
    d = tmp_path_factory.mktemp("player")
    (d / "shim.cpp").write_text(SHIM)
    c = os.path.join(ROOT, "firmware", "components")
    subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC", f"-I{c}/getup/include", f"-I{c}/imu/include",
                    str(d / "shim.cpp"), f"{c}/getup/getup.cpp", f"{c}/imu/imu.cpp", "-o", str(d / "p.so")], check=True)
    lib = ctypes.CDLL(str(d / "p.so"))
    lib.phase.restype = ctypes.c_float
    return lib


@pytest.fixture(scope="module")
def ref():
    if not os.path.exists(GF.policy_profile.files("v6arkneel")["rise_ref_h"]):
        pytest.skip("build/policy/v6arkneel absent: `make policy`")
    return GF.Reference("v6arkneel")


def floats(a):
    return np.ascontiguousarray(a, dtype=np.float32).ctypes.data_as(ctypes.POINTER(ctypes.c_float))


def quat_of(g):
    """A body -> world quaternion whose gravity in the body frame is the unit vector g: the shortest turn of g to z"""
    w = 1.0 + g[2]
    q = np.array([w, g[1], -g[0], 0.0]) if w > 1e-6 else np.array([0.0, 1.0, 0.0, 0.0])
    return (q / np.linalg.norm(q)).astype(np.float32)


def tilted(g, deg):
    """g turned by deg about an axis across it"""
    axis = np.cross(g, [0.0, 1.0, 0.0] if abs(g[1]) < 0.9 else [1.0, 0.0, 0.0])
    axis /= np.linalg.norm(axis)
    a = np.radians(deg)
    return g * np.cos(a) + np.cross(axis, g) * np.sin(a)


class Flight:
    """A record written tick by tick, as the armed loop writes it (firmware/main/flight_rec.cpp recordCtrl)."""

    def __init__(self, boot=7):
        self.packets, self.seq, self.k, self.boot = [], 0, 0, boot

    def head(self, k):
        self.seq += 1
        t = int(k * 20_000)
        return dict(boot_id=self.boot, seq=self.seq, t_utc_us=1_800_000_000_000_000 + t, t_boot_us=5_000_000 + t)

    def tick(self, quat, phase, goal, pos, fresh=None, valid=True, torque=True, **kw):
        ok = np.ones(16, dtype=bool) if fresh is None else fresh
        js = [dict(bus=b, pos=int(pos[i]), goal=int(goal[i]) if torque else 0, flags=F.JF_DRIVEN
                   | (F.JF_FB_OK if ok[i] else 0) | (F.JF_GOAL_VALID if torque else 0),
                   voltage_dv=kw.get("volts", 121), current=kw.get("current", 30), load=-kw.get("load", 200))
              for i, b in enumerate(POLICY)]
        cmd = [0.0] * 7
        cmd[GF.PHASE_CMD] = phase if torque else 0.0
        if not kw.get("lose"):
            self.packets.append(F.encode_tick(self.head(self.k), dict(
                source=F.SRC_CTRL, tick=self.k, work_us=kw.get("work", 15000), fb_read_us=4800, joints=js,
                flags=F.TF_FB_READ | (F.TF_IMU_VALID if valid else 0) | (F.TF_TORQUE if torque else F.TF_FALLEN),
                link_state=0 if torque else GF.LINK_FALLEN, quat=[float(v) for v in quat], ctrl=dict(cmd=cmd))))
        self.k += 1

    def event(self, code, text, a=0, b=0):
        self.packets.append(F.encode_event(self.head(self.k), dict(code=code, text=text, a=a, b=b)))

    def hello(self, late=0, worst=15400):
        self.packets.append(F.encode_hello(self.head(self.k), dict(fw="test", ctrl_late=late, ctrl_worst_us=worst)))

    def load(self, path):
        with open(path, "wb") as f:
            f.write(R.FILE_MAGIC + b"{}\n")
            for p in self.packets:
                f.write(R.REC.pack(len(p), 1_800_000_000_000_000) + p)
        return R.load(str(path))


def fly(lib, ref, flight, n, off=lambda i: 0.0, err=lambda i: np.zeros(16), fresh=lambda i: np.ones(16, dtype=bool),
        valid=lambda i: True, front=True, **kw):
    """A get-up of at most n ticks through the firmware's guard, into `flight`. off(i): deg from the recording; err(i):
    steps between goal and position. Returns the firmware's [(off, joints_off)] and (tick, event) of its end."""
    lib.setup(ref.frames, floats(ref.gravity), ref.prone_start, ref.stand_from)
    k = ref.prone_start if front else 0
    goal = np.full(16, 2048)
    pos = np.zeros(16, dtype=int)
    said, end = [], None
    rad = np.float32(2 * np.pi / 4096)
    for i in range(n):
        quat = quat_of(tilted(ref.gravity[k].astype(float), off(i) if i else 0.0))
        ok = fresh(i)
        pos = np.where(ok, goal + err(i), pos) if i else goal
        event = 0
        if i == 0:
            assert lib.begin(floats(quat)) == (2 if front else 1)
            said.append((np.nan, -1))
        else:
            out = np.full(2, -1, dtype=np.float32)
            event = lib.judge(int(valid(i)), floats(quat), floats((goal - 2048) * rad), floats((pos - 2048) * rad),
                              ok.ctypes.data_as(ctypes.POINTER(ctypes.c_bool)), floats(out))
            said.append(tuple(out) if event != 1 else (np.nan, -1))
        if event > 1:
            flight.tick(quat, 0.0, goal, pos, ok, valid(i), torque=False, **kw)
            flight.event(F.EV_FALL, f"GET-UP: {GF.RULES[EVENTS[event]]} (x)", a=1)
            return said, (i, EVENTS[event])
        new = 2048 + np.rint(300 * np.sin(0.01 * i + np.arange(16))).astype(int)
        flight.tick(quat, lib.phase(), new, pos, ok, valid(i), **kw)
        goal = new
        if event == 1:
            flight.event(F.EV_FALL, "GET-UP: standing (1 deg from the reference)", a=1)
            end = (i, "stood")
        k = min(k + 1, ref.frames - 1)
        lib.advance()
        if end and i > end[0] + 10:
            break
    flight.event(F.EV_MODE, "bench", a=2, b=GF.ACCEPTED)
    return said, end


def same(s, ref, said, end):
    """the tool's replay of the file's last get-up is the firmware's"""
    run = GF.find_getups(s, [ref])[-1]
    rp = GF.replay(run, LIMITS)
    last = end[0] if end else len(said) - 1
    fw = np.array(said[:last + 1], dtype=float)
    judged = np.isfinite(rp["off"][:last + 1])
    assert np.abs(rp["off"][:last + 1] - fw[:, 0])[judged].max() < TOL_DEG
    counted = fw[:, 1] >= 0
    assert (rp["joints_off"][:last + 1][counted] == fw[:, 1][counted]).all()
    if end and end[1] == "stood":
        assert (rp["stood"], rp["phase_stood"], rp["rule"]) == (end[0], end[0], None)
    else:
        assert (rp["trip"], rp["rule"], rp["stood"]) == (*(end or (None, None)), None)
    return run, rp


def test_the_limits_are_read_from_the_firmware():
    assert LIMITS == dict(off_deg=45, off_ms=1000, late_ms=2000, joint_deg=30, joints=4, joints_ms=1000, silent_ms=200,
                          stand_up_z=0.9, stand_ticks=25, lying_gx=0.86603, land_dv=99, land_ticks=25)


@pytest.mark.parametrize("seed", range(24))
def test_the_replay_is_the_firmwares_guard(player, ref, tmp_path, seed):
    """Drifts that go over the lines and come back, servos that fall silent, an attitude that drops out."""
    rng = np.random.default_rng(seed)
    n = 900
    slow = np.cumsum(rng.normal(0, 1, (n, 17)), axis=0) * 0.5
    off = np.abs(20 + 3 * slow[:, 0])
    err = (slow[:, 1:] * (45 if seed < 12 else 5)).astype(int)       # from seed 12 on, the torso's rule has its turn
    quiet = np.cumsum(rng.random((n, 16)) < 0.02, axis=0) % 2 == 1
    lost = np.cumsum(rng.random(n) < 0.01) % 8 == 7
    fl = Flight()
    said, end = fly(player, ref, fl, n, lambda i: min(off[i], 170), lambda i: err[i],
                    lambda i: ~quiet[i] if seed % 2 else np.ones(16, dtype=bool), lambda i: not (lost[i] and seed % 3),
                    front=bool(seed % 4))
    same(fl.load(tmp_path / "x.frec"), ref, said, end)


def test_the_random_flights_reach_both_rules(player, ref):
    """(what the test above would be worth nothing without)"""
    ends = [fly(player, ref, Flight(), 200, lambda i: 46.0)[1], fly(player, ref, Flight(), 200, err=lambda i: np.r_[
        np.full(4, 342), np.zeros(12)].astype(int))[1]]
    assert ends == [(50, "off_reference"), (50, "not_following")]


@pytest.mark.parametrize("joints,steps,off,end", [
    (4, 341, 0.0, None), (3, 2000, 0.0, None), (0, 0, 44.9, None), (4, 342, 0.0, (50, "not_following")),
    (0, 0, 45.1, (50, "off_reference"))])
def test_both_sides_of_every_line(player, ref, tmp_path, joints, steps, off, end):
    fl = Flight()
    e = np.r_[np.full(joints, steps), np.zeros(16 - joints)].astype(int)
    said, got = fly(player, ref, fl, 120, lambda i: off, lambda i: e)
    assert got == end
    same(fl.load(tmp_path / "x.frec"), ref, said, got)


def test_standing_and_not_standing_at_the_end(player, ref, tmp_path):
    fl = Flight()
    said, end = fly(player, ref, fl, 2400)
    assert end[1] == "stood"
    s = fl.load(tmp_path / "a.frec")
    same(s, ref, said, end)
    fl = Flight()
    said, end = fly(player, ref, fl, 2400, lambda i: 40.0)          # too far over to count as standing
    assert end[1] == "not_up"
    s = fl.load(tmp_path / "b.frec")
    run, _ = same(s, ref, said, end)
    assert GF.analyse(s, run, LIMITS)[0]["end"]["how"] == "guard"


def report(fl, ref, path, **kw):
    s = fl.load(path)
    run = GF.find_getups(s, [ref])[-1]
    return GF.analyse(s, run, LIMITS, **kw)[0]


def standing(player, ref, tmp_path, late=(0, 0), worst=(0, 15400), **kw):
    fl = Flight()
    fl.hello(late[0], worst[0])
    fly(player, ref, fl, 2400, **kw)
    fl.hello(late[1], worst[1])
    return report(fl, ref, tmp_path / "s.frec")


def test_a_clean_record_is_clean(player, ref, tmp_path):
    r = standing(player, ref, tmp_path)
    assert r["not_clean"] == [] and r["missing"] == [] and r["end"]["how"] == "bench"
    assert r["time"] == dict(work_max_us=15000, work_over_limit=0, released=0, late=0, worst_us=15400,
                             worst_is_bound=False, read_max_us=4800)
    c = r["power"]["current"]
    assert c["figures"]["peak"] == pytest.approx(16 * 30 * 0.0065) and r["power"]["voltage"]["margin"] == pytest.approx(2.2)


def test_late_ticks_come_from_the_robots_own_count(player, ref, tmp_path):
    r = standing(player, ref, tmp_path, late=(3, 5), worst=(21000, 21000))
    assert r["time"]["late"] == 2 and r["time"]["worst_is_bound"] and "2 late ticks" in r["not_clean"]
    r = standing(player, ref, tmp_path, work=20500)
    assert r["time"]["work_over_limit"] > 1000 and any("late ticks" in x for x in r["not_clean"])


def test_what_is_missing_is_said_to_be_missing(player, ref, tmp_path, capsys):
    fl = Flight()
    fly(player, ref, fl, 2400, volts=0, current=0)
    r = report(fl, ref, tmp_path / "s.frec")
    assert r["power"]["current"] is None and r["power"]["voltage"] is None
    assert r["time"]["late"] is None and r["time"]["worst_us"] is None and r["firmware"] is None
    assert len(r["missing"]) == 2 and any("count of late ticks is missing" in x for x in r["not_clean"])
    text = GF.show(r, LIMITS)
    assert "late ticks missing" in text and "CURRENT  missing" in text and "VOLTAGE  missing" in text
    # no attitude at all
    fl = Flight()
    fly(player, ref, fl, 100, valid=lambda i: False)
    r = report(fl, ref, tmp_path / "t.frec")
    assert r["torso"] is None and "TORSO    missing" in GF.show(r, LIMITS)


def test_a_working_servo_that_reads_no_current(player, ref, tmp_path):
    fl = Flight()
    fly(player, ref, fl, 100, load=500)
    for i, p in enumerate(fl.packets):
        t = F.decode(p)
        if t["type"] == F.T_TICK:
            t["joints"][3]["current"] = 0
            fl.packets[i] = F.encode_tick(t, t)
    r = report(fl, ref, tmp_path / "s.frec")
    assert r["power"]["current"]["silent"] == [F.BUS_JOINT_NAMES[POLICY[3]]] and "stayed 0" in r["missing"][0]


def test_the_pack_guards_line(player, ref, tmp_path):
    r = standing(player, ref, tmp_path, volts=99)
    v = r["power"]["voltage"]
    assert v["margin"] == 0 and v["at_line_s"] > 30 and any("9.9 V" in x for x in r["not_clean"])


def test_lost_packets_are_bridged_and_counted(player, ref, tmp_path):
    """Single holes change nothing but the count; a long one is not called clean, and it is still one get-up."""
    fl = Flight()
    said, end = fly(player, ref, fl, 2400)
    ticks = [i for i, p in enumerate(fl.packets) if F.decode_header(p)["type"] == F.T_TICK]
    gone = {ticks[i] for i in (300, 500, 501, *range(900, 940))}
    fl.packets = [p for i, p in enumerate(fl.packets) if i not in gone]
    s = fl.load(tmp_path / "x.frec")
    runs = GF.find_getups(s, [ref])
    assert len(runs) == 1
    r, rp = GF.analyse(s, runs[0], LIMITS)
    assert r["lost_ticks"] == 43 and r["longest_hole"] == 40 and rp["stood"] == end[0] and r["disagree"] == []
    assert any("800 ms of the record are missing" in x for x in r["not_clean"])


def test_a_lost_stop_is_still_known_from_what_the_robot_said(player, ref, tmp_path):
    fl = Flight()
    _, end = fly(player, ref, fl, 200, lambda i: 60.0)
    assert end[1] == "off_reference"
    fl.packets = [p for p in fl.packets if not (F.decode_header(p)["type"] == F.T_TICK
                                                and not F.decode(p)["flags"] & F.TF_TORQUE)]
    r = report(fl, ref, tmp_path / "x.frec")
    assert r["end"]["how"] == "guard" and r["end"]["rule"] == "off_reference" and r["disagree"]


def test_a_silent_imu_is_not_called_a_fall(player, ref, tmp_path):
    fl = Flight()
    fly(player, ref, fl, 200)
    fl.tick(quat_of(ref.gravity[ref.prone_start].astype(float)), 0.0, np.full(16, 2048), np.full(16, 2048), torque=False)
    fl.event(F.EV_FALL, "IMU LOST while armed: silent for 104 ms; loop disarmed, torque off", a=1, b=1)
    r = report(fl, ref, tmp_path / "x.frec")
    assert r["end"]["how"] == "imu" and "104 ms" in r["end"]["text"] and r["not_clean"], r["end"]


def test_several_getups_refusals_and_walks(player, ref, tmp_path, capsys):
    fl = Flight()
    for i in range(50):                                        # an armed walk: no phase
        fl.tick(quat_of(np.array([0, 0, 1.0])), 0.0, np.full(16, 2048), np.full(16, 2048))
    fl.k += 10
    fl.tick(quat_of(np.array([0, 0, 1.0])), 0.0, np.full(16, 2048), np.full(16, 2048), torque=False)
    fl.event(F.EV_FALL, "GET-UP refused: not lying on its back or front (or no IMU); disarmed, no torque", a=1)
    fl.k += 10
    fly(player, ref, fl, 300, lambda i: 60.0)                  # stopped, and armed again at once
    fl.k += 3
    said, end = fly(player, ref, fl, 300, front=False)
    path = tmp_path / "x.frec"
    s = fl.load(path)
    runs = GF.find_getups(s, [ref])
    assert len(runs) == 2 and runs[1]["limp"] is None
    same(s, ref, said, end)
    assert GF.refusals(s, LIMITS)[0]["off_flat_deg"] == pytest.approx(90)
    assert GF.main([str(path), "--list"]) == 0
    text = capsys.readouterr().out
    assert "refused" in text and "1  " in text and "from the back" in text
    first = GF.analyse(s, runs[0], LIMITS, runs[1]["ticks"][0]["t_boot_us"])[0]
    assert first["end"]["rule"] == "off_reference" and first["disagree"] == []


def test_a_record_without_a_getup(tmp_path, ref):
    fl = Flight()
    fl.hello()
    fl.load(tmp_path / "x.frec")
    assert GF.main([str(tmp_path)]) == 2


# -- CLEAN only when everything it needs was seen and good ---------------------------------------------------------
UP = quat_of(np.array([0, 0, 1.0]))
MID = np.full(16, 2048)


class Stood:
    """A clean get-up of which one thing is then changed; judge() is what the command line makes of it."""

    def __init__(self, player, ref, path, capsys, **kw):
        self.fl, self.path, self.capsys = Flight(), path, capsys
        self.fl.hello(0, 0)
        self.fl.k += 5
        self.end = fly(player, ref, self.fl, 2400, **kw)[1]
        self.fl.packets.pop()                                  # each case benches for itself

    def bench(self, b=1):
        self.fl.event(F.EV_MODE, "bench", a=2, b=b)
        self.fl.event(F.EV_MODE, "bench", a=0, b=b)

    def edit(self, change):
        """change(tick's number in the record, tick): False drops it"""
        out, n = [], 0
        for p in self.fl.packets:
            t = F.decode(p)
            if t["type"] == F.T_TICK:
                keep = change(n, t) is not False
                n += 1
                if not keep:
                    continue
                p = F.encode_tick(t, t)
            out.append(p)
        self.fl.packets = out

    def judge(self, late=50, args=()):
        self.fl.k += late
        self.fl.hello(0, 15400)
        self.fl.load(self.path)
        self.capsys.readouterr()
        code = GF.main([str(self.path), *args])
        return code, self.capsys.readouterr().out


@pytest.fixture
def stood(player, ref, tmp_path, capsys):
    return lambda **kw: Stood(player, ref, tmp_path / "x.frec", capsys, **kw)


def not_clean(got, *reasons):
    code, text = got
    assert code == 1 and "NOT CLEAN" in text
    why = text.split("NOT CLEAN")[1]
    for r in reasons:
        assert r in why, text


def test_the_ordinary_ends_are_clean(stood):
    f = stood()
    f.bench()
    code, text = f.judge()
    assert code == 0 and "\nCLEAN" in text
    f = stood()                                                # power lite: the disarm takes the rail, `home` brings it back
    f.bench()
    f.fl.event(F.EV_RAIL, "rail: OFF (disarm)", a=0, b=0)
    f.fl.event(F.EV_RAIL, "rail: ON at 12.1 V", a=3, b=0)
    f.fl.event(F.EV_MODE, "bench", a=0, b=8)
    assert f.judge()[0] == 0


@pytest.mark.parametrize("b,why", [(0, "no arm result"), (3, "a fall"), (12, "flail guard"), (13, "soft stop"),
                                   (14, "rail went down"), (99, "unknown to this tool")])
def test_only_an_ordinary_disarm_is_an_end(stood, b, why):
    f = stood()
    f.bench(b)
    not_clean(f.judge(), why)


@pytest.mark.parametrize("text,fault", [
    ("rail: OFF (rail collapsed)", 2), ("rail FAULT: RAIL LOST (RAIL_V collapsed while on)", 2), ("E-stop latched", 0),
    ("rail: OFF (E-stop pressed)", 0), ("rail: OFF (disarm)", 3), ("rail: something new", 0)])
def test_a_rail_that_went_by_itself(stood, text, fault):
    f = stood()
    f.fl.event(F.EV_RAIL, text, a=0, b=fault)
    f.bench()                                                  # the rail alone is enough, whatever the arm result
    not_clean(f.judge(), text)


def test_the_rail_texts_are_the_firmwares():
    cli = open(os.path.join(ROOT, "firmware", "main", "cli.cpp")).read()
    guard = open(os.path.join(ROOT, "firmware", "components", "railguard", "railguard.cpp")).read()
    assert '"rail: ON at' in cli and '"rail: OFF (%s)"' in cli and 'DropWhy::kDisarm: return "disarm";' in guard
    proto = open(os.path.join(ROOT, "firmware", "components", "linkproto", "include", "linkproto", "protocol.h")).read()
    for name, value in (("kAccepted", GF.ACCEPTED), ("kDisarmedFall", 3), ("kDisarmedFlail", 12), ("kDisarmedStop", 13),
                        ("kRailDown", 14)):
        assert re.search(rf"\b{name} = {value}\b", proto), name


@pytest.mark.parametrize("code,text,a,b", [
    (F.EV_FALL, "armed fall at 47 deg: loop disarmed, torque off", 1, 1), (F.EV_STOP, "soft stop", 0, 1),
    (F.EV_FLAIL, "flail: l_knee", 0, 0),
    (F.EV_FALL, "GET-UP: a rule this tool does not know (3 deg from the reference); limp", 1, 0)])
def test_what_the_robot_said_counts_without_its_limp_tick(stood, code, text, a, b):
    f = stood()
    f.fl.k += 1
    f.fl.event(code, text, a=a, b=b)
    f.bench()                                                  # even with an ordinary arm result
    not_clean(f.judge(), text)


def test_a_record_that_stops_after_the_stand(stood):
    f = stood()
    not_clean(f.judge(late=500), "how it ended is not known")
    f = stood()                                                # the bench is there, the seconds before it are not
    f.fl.k += 100
    f.bench()
    not_clean(f.judge(), "before the disarm are missing")


def test_a_limp_tick_after_a_long_hole(stood):
    f = stood()
    f.fl.k += 300
    f.fl.tick(UP, 0.0, MID, MID, torque=False)
    not_clean(f.judge(), "it fell after it stood", "6000 ms of the record are missing in one piece")


def test_a_refused_arm_after_a_clean_getup_is_not_its_limp_tick(stood):
    f = stood()
    f.bench()
    f.fl.k += 400
    f.fl.event(F.EV_MODE, "run", a=3, b=1)
    f.fl.tick(UP, 0.0, MID, MID, torque=False)
    f.fl.event(F.EV_FALL, "GET-UP refused: not lying on its back or front (or no IMU); disarmed, no torque", a=1)
    assert f.judge()[0] == 0


def test_a_frozen_imu(stood):
    def freeze(f, top):
        f.edit(lambda n, t: t.update(imu_age_us=4000 if n < f.end[0] - 40 else min(4000 + (n - f.end[0] + 40) * 20000, top)))
        f.bench()
        return f.judge()
    assert freeze(stood(), 100_000)[0] == 0
    got = freeze(stood(), 2_000_000)
    not_clean(got, "the IMU stopped")
    assert "THE IMU STOPPED" in got[1]


@pytest.mark.parametrize("joints,first,last,why", [
    (1, 1, 9999, "did not answer"), (3, 1, 9999, "did not answer"), (4, 500, 558, "off or silent for 0.98 s"),
    (4, 500, 9999, "4 joints were silent for 1 s"), (1, 500, 510, "did not answer for 0.20 s"), (1, 500, 509, None),
    (1, 1908, 9999, "did not answer for 0.2")])
def test_silent_joints(stood, joints, first, last, why):
    """(the last one falls silent only after the stand, at 1907)"""
    f = stood(fresh=lambda i: np.array([not (j < joints and first <= i < last) for j in range(16)]))
    f.bench()
    got = f.judge(args=["--json", str(f.path) + ".json"])
    if why:
        not_clean(got, why)
    else:
        assert got[0] == 0
    assert "Infinity" not in open(str(f.path) + ".json").read()


def test_half_a_second_over_a_rules_angle(stood):
    """The joints for 0.98 s (tripped by nothing), and the torso alike: no get-up that stood in simulation was past
    45 deg for more than 0.24 s (docs/design-v6/2026-12-29-getup-firmware.md, "The guard")."""
    four = np.r_[np.full(4, 455), np.zeros(12)].astype(int)
    for n, clean in ((49, False), (26, False), (25, True)):
        f = stood(err=lambda i, n=n: four if 500 <= i < 500 + n else np.zeros(16, dtype=int))
        f.bench()
        got = f.judge()
        assert got[0] == 0 if clean else "were over 30 deg off" in got[1].split("NOT CLEAN")[1]
    f = stood(off=lambda i: 46.0 if 500 <= i < 526 else 0.0)
    f.bench()
    not_clean(f.judge(), "over 45 deg from the recording for 0.52 s")


def test_many_short_holes(stood):
    for every, clean in ((60, True), (40, False)):             # 1.7 % and 2.5 %
        f = stood()
        f.bench()
        f.edit(lambda n, t, every=every: n % every != every - 1)
        got = f.judge()
        if clean:
            assert got[0] == 0, got[1]
        else:
            not_clean(got, "% of the ticks are missing")
    f = stood()
    f.bench()
    f.edit(lambda n, t: n <= 5 or n % 30 >= 25)
    not_clean(f.judge(), "% of the ticks are missing")


@pytest.mark.parametrize("ticks", [0, 1, 2, 3])
def test_a_later_getup_cut_off_at_once(stood, ref, ticks):
    f = stood()
    f.bench()
    f.fl.k += 50
    f.fl.hello(0, 15400)
    f.fl.k += 400
    f.fl.event(F.EV_MODE, "run", a=3, b=1)
    k = ref.prone_start
    for i in range(ticks):
        f.fl.tick(quat_of(ref.gravity[k + i].astype(float)), float(np.float32(k + i) / np.float32(ref.frames)), MID, MID)
    f.fl.event(F.EV_RAIL, "rail FAULT: RAIL LOST (RAIL_V collapsed while on)", a=0, b=2)
    f.bench(14)
    code, text = f.judge()
    assert code == 1
    if ticks < 3:                                              # with three it is a get-up of its own, and not clean
        not_clean((code, text), "after this get-up, armed", "not recognised" if ticks else "no tick of it is on record")
        assert GF.main([str(f.path), "--list"]) == 1


def test_a_later_stand_and_fall_without_its_getup(stood):
    f = stood()
    f.bench()
    f.fl.k += 200
    f.fl.hello(0, 15400)
    for _ in range(20):
        f.fl.tick(UP, 1.0, MID, MID)
    f.fl.tick(UP, 0.0, MID, MID, torque=False)
    f.fl.event(F.EV_FALL, "armed fall at 47 deg: loop disarmed, torque off", a=1, b=1)
    not_clean(f.judge(), "20 recorded ticks: not recognised as a get-up")


@pytest.mark.parametrize("batt,link,why", [(1, 0, "the pack guard had tripped"), (0, GF.LINK_LAND, "low_batt_land"),
                                           (0, GF.LINK_SAFE, "low_batt_safe")])
def test_the_pack_guard_without_a_servo_voltage(stood, batt, link, why):
    f = stood(volts=0)
    f.bench()

    def low(n, t):
        if n >= f.end[0]:
            t["ctrl"]["batt"], t["link_state"] = batt, link
    f.edit(low)
    not_clean(f.judge(), why)


def test_the_file_with_the_getup_is_found(stood, tmp_path, capsys):
    """After `rotate` the benched robot opens the next file at once: empty while the collector buffers, then idle."""
    d = tmp_path / "hw"
    d.mkdir()

    def put(name, at, flight=None, data=None):
        if flight is None:
            (d / name).write_bytes(data)
        else:
            flight.load(d / name)
        os.utime(d / name, (at, at))

    def run():
        capsys.readouterr()
        return GF.main([str(d)]), capsys.readouterr().out
    f = stood()
    f.bench()
    f.judge()
    put("a.frec", 1000, f.fl)
    idle = Flight()
    idle.hello()
    put("b.frec", 2000, idle)
    put("c.frec", 3000, data=b"")
    code, text = run()
    assert code == 0 and f"file {d / 'a.frec'}, last written" in text
    assert f"passed over {d / 'b.frec'}" in text and f"passed over {d / 'c.frec'}" in text and "not readable" in text
    put("e.frec", 5000, data=b"half a header")                 # content, and not readable: it may hold anything
    not_clean(run(), "e.frec cannot be read")
    put("e.frec", 500, data=b"half a header")
    assert run()[0] == 0
    walk = Flight()
    for _ in range(5):
        walk.tick(UP, 0.0, MID, MID)
    put("g.frec", 6000, walk)
    not_clean(run(), "g.frec: armed with torque", "5 recorded ticks")
    # named outright: a message and 2, no traceback
    assert GF.main([str(d / "c.frec")]) == 2 and "not readable" in capsys.readouterr().out


def test_the_models_are_supply_rs():
    """The same pricing of duty, speed and voltage as experiments/supply-r/supply_r.py, idle current included."""
    sys.path.insert(0, os.path.join(ROOT, "experiments", "supply-r"))
    import supply_r
    rng = np.random.default_rng(0)
    d = dict(load=rng.integers(-1000, 1001, (200, 12)), speed=rng.integers(-3000, 3001, (200, 12)),
             V=rng.uniform(10, 12.6, (200, 12)), cur=np.zeros((200, 12)))
    want = supply_r.currents(d)
    got = GF.model_amps(list(supply_r.LEGS), d["load"], d["speed"], d["V"])
    assert got["lower"] == pytest.approx(want["bridge"]) and got["upper"] == pytest.approx(want["motor"])


def test_the_simulated_currents_are_the_records():
    """SIM_AMPS is the table of docs/design-v6/2027-01-01-kneel-getup-current.md, body C, the students."""
    text = open(os.path.join(ROOT, "docs", "design-v6", "2027-01-01-kneel-getup-current.md")).read()
    parts = dict(back=text.split("**From the back**")[1].split("**From the front**")[0],
                 front=text.split("**From the front**")[1].split("\n- ")[0])
    for profile, name in (("v6arkneel", "kneel, student"), ("v6ar", "old, student")):
        for start, part in parts.items():
            row = next(ln for ln in part.splitlines() if name in ln and "| C |" in ln).replace("*", "").split("|")
            row = [x.strip() for x in row]
            pair = [float(row[i].split()[0]) for i in (5, 4)]
            ms100, s1 = ([float(v) for v in row[i].split("/")][::-1] for i in (6, 7))
            assert GF.SIM_AMPS[profile][start] == {"peak": tuple(pair), "100 ms": tuple(ms100), "1 s": tuple(s1)}
