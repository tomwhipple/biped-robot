"""The leg odometry (link/leg_odom.py, #88) against the truth: track-player walks in the CPU plant; and the
firmware's own path to it (firmware/main/leg_odom_feed.h, through host/sil_odom.cpp) on the same walks.

The odometry reads the links' own angles here, not the encoders': the plant's hips have roll play past the
encoder and the plant gives no servo load to predict it by, so only the arithmetic is on trial. What is left is
the feet's own slip and roll on the floor. The load term is tested on the robot's numbers: in Python in
tests/test_leg_odom.py, and here through the firmware's path, where its sign depends on the servo's direction.
"""
import ctypes
import json
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _d in (os.path.join("experiments", "leg-odometry"), os.path.join("experiments", "roll-balance"), "link"):
    sys.path.insert(0, os.path.join(ROOT, _d))

ALL = (1 << 12) - 1


class Wired:
    """What the firmware's loops run, fed what the loops read: ticks, register 60, the fused attitude."""

    def __init__(self):
        import leg_odom as L
        import sil_gait as G
        self.lib = lib = ctypes.CDLL(G.LIB)
        i32p, f32p = ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_float)
        lib.sil_odom_new.restype, lib.sil_odom_new.argtypes = ctypes.c_void_p, [i32p, i32p]
        lib.sil_odom_free.restype, lib.sil_odom_free.argtypes = None, [ctypes.c_void_p]
        lib.sil_odom_reset.restype, lib.sil_odom_reset.argtypes = None, [ctypes.c_void_p]
        lib.sil_odom_tick.restype = ctypes.c_uint32
        lib.sil_odom_tick.argtypes = [ctypes.c_void_p, i32p, i32p, ctypes.c_uint32, f32p, ctypes.c_int,
                                      ctypes.c_int32, f32p]
        lib.sil_odom_frame.restype = ctypes.c_uint32
        lib.sil_odom_frame.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int32, ctypes.c_uint64,
                                       ctypes.c_char_p]
        self.zero = np.array([G.CAL[n][0] for n in L.LEG], np.int32)        # the robot's calibration
        self.dir = np.array([G.CAL[n][1] for n in L.LEG], np.int32)
        assert {-1, 1} == set(self.dir.tolist())
        self.h = lib.sil_odom_new(self.zero.ctypes.data_as(i32p), self.dir.ctypes.data_as(i32p))
        self.i32p, self.f32p, self.held = i32p, f32p, 0

    def step(self, q, quat, load, ok=ALL):
        pos = (self.zero + np.round(np.asarray(q) * 4096.0 / (2.0 * math.pi)) * self.dir).astype(np.int32)
        reg60 = (np.round(1e3 * np.asarray(load)) * self.dir).astype(np.int32)
        self.pos, self.reg60 = pos, reg60
        quat, out = np.asarray(quat, np.float32), np.zeros(4, np.float32)
        self.held = self.lib.sil_odom_tick(self.h, pos.ctypes.data_as(self.i32p), reg60.ctypes.data_as(self.i32p),
                                           ok, quat.ctypes.data_as(self.f32p), 1, 2000, out.ctypes.data_as(self.f32p))
        return out[:3].astype(float)

    def frame(self, boot_id=1000, after_us=0, utc_us=0):
        """What the firmware puts on the link now (firmware/main/leg_odom.cpp linkFrame)."""
        out = ctypes.create_string_buffer(64)
        n = self.lib.sil_odom_frame(self.h, boot_id, after_us, utc_us, out)
        return out.raw[:n]

    def reset(self):
        self.lib.sil_odom_reset(self.h)

    def close(self):
        self.lib.sil_odom_free(self.h)


@pytest.fixture
def wired():
    try:
        w = Wired()
    except OSError:
        pytest.skip("libctrl_sil.so not built (make sil)")
    yield w
    w.close()


@pytest.mark.slow
@pytest.mark.parametrize("direction, mm, deg", [("fwd", 100.0, None), ("turnL", None, 30.0)])
def test_the_pose_follows_the_torso(wired, direction, mm, deg):
    """6 steps of 4 s. Measured 2026-12-18: at most 6.4 mm (fwd) and 5.2 mm (turnL) off at any tick."""
    import sim_walk
    w = sim_walk.walk(direction)
    est, true = sim_walk.errors(w)
    assert not w["run"]["fell"]
    assert 1e3 * true[-1, 0] > mm if mm else np.degrees(true[-1, 2]) > deg      # it did walk / turn
    assert 1e3 * np.linalg.norm(est[:, :2] - true[:, :2], axis=1).max() < 10.0
    assert np.degrees(np.abs(est[:, 2] - true[:, 2]).max()) < 0.01

    # The firmware's path on the same trajectory: the truth, the sign of the turn and Python's pose.
    fw = np.array([wired.step(q, quat, [0.0] * 12) for q, quat in zip(w["link"], w["quat"])])
    off = 1e3 * np.linalg.norm(fw[:, :2] - true[:, :2], axis=1).max()
    from_py = 1e3 * np.linalg.norm(fw[:, :2] - est[:, :2], axis=1).max()
    print(f"{direction}: firmware path {off:.2f} mm off the torso at worst, {from_py:.2f} mm off Python")
    assert wired.held == 0
    assert off < 10.0
    assert from_py < 1.5                                                        # the encoder's step
    assert np.degrees(np.abs(fw[:, 2] - true[:, 2]).max()) < 0.01


def _recorded_walk():
    with open(os.path.join(ROOT, "experiments", "leg-odometry", "data", "r4_varM_fwd20.json")) as f:
        d = json.load(f)
    quat = np.array(d["quat_1e4"], float)
    return d, np.array(d["q_mrad"]) * 1e-3, quat / np.linalg.norm(quat, axis=1, keepdims=True), \
        np.array(d["load_permille"]) * 1e-3


def test_the_firmwares_path_on_a_recorded_walk(wired):
    """The robot's own walk of tests/test_leg_odom.py, with its hip loads, through ticks and directions: the overhead
    tracker's net motion, and Python's. The load's sign is what this holds: the other way round the walk reads more
    than 45 mm off (there)."""
    import leg_odom as L
    d, q, quat, load = _recorded_walk()
    o = L.LegOdom()
    py = np.array([o.step(*r) for r in zip(q.tolist(), quat.tolist(), load.tolist())])
    fw = np.array([wired.step(*r) for r in zip(q, quat, load)])
    assert 1e3 * np.linalg.norm(fw[:, :2] - py[:, :2], axis=1).max() < 1.5
    assert np.degrees(np.abs(fw[:, 2] - py[:, 2]).max()) < 0.01
    t = np.array(d["t_ms"]) * 1e-3
    a, b = np.median(fw[t <= d["rest_s"]], 0), np.median(fw[t >= t[-1] - d["rest_s"]], 0)
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[:2] - a[:2]
    x, y, yaw = d["tracker_net_mm_mm_deg"]
    assert math.hypot(1e3 * (c * dx + s * dy) - x, 1e3 * (-s * dx + c * dy) - y) < 20
    assert abs(math.degrees(b[2] - a[2]) - yaw) < 2.5


def test_the_pose_on_the_link(wired):
    """The recorded walk's pose, framed by the firmware's code and read by the host's: no pose before the first
    reading, the walk's own numbers after it, an age that grows while readings are unusable, a new epoch on reset."""
    import protocol as P
    d, q, quat, load = _recorded_walk()
    none = P.decode_from_robot(wired.frame())
    assert none == P.LegPose(valid=False, epoch=1000) and none.x is None
    for k in range(len(q)):
        x, y, yaw = wired.step(q[k], quat[k], load[k])
        p = P.decode_from_robot(wired.frame(after_us=7300, utc_us=1_790_000_000_000_000 + k))
        assert p.valid and p.epoch == 1000 and p.age_ms == 7 and p.t_us == 1_790_000_000_000_000 + k
        assert abs(p.x - x) < 1e-6 and abs(p.y - y) < 1e-6 and abs(p.yaw - yaw) < 1.5e-6
    assert math.hypot(p.x, p.y) > 0.05
    for _ in range(5):                                      # a silent servo: the pose holds and ages
        wired.step(q[0], quat[0], load[0], ok=ALL & ~1)
    held = P.decode_from_robot(wired.frame())
    assert (held.x, held.y, held.yaw) == (p.x, p.y, p.yaw) and held.age_ms == 100
    wired.reset()
    assert P.decode_from_robot(wired.frame()) == P.LegPose(valid=False, epoch=1001)
    wired.step(q[0], quat[0], load[0])
    p = P.decode_from_robot(wired.frame())
    assert p.valid and p.epoch == 1001 and (p.x, p.y, p.yaw) == (0.0, 0.0, 0.0)     # a real pose, at the origin


def test_the_flight_record_check(wired, tmp_path, capsys):
    """experiments/leg-odometry/onboard.py on a session as a LEG_ODOM=1 image records it: each `odom` event ahead of
    its tick, one tick with a silent servo. It agrees with the firmware's path, and sees a pose that is wrong."""
    import onboard as O
    F, R = O.F, O.R
    d, q, quat, load = _recorded_walk()

    def session(path, scale):
        seq, rows = 1, []

        def put(buf):
            rows.append(R.REC.pack(len(buf), 1_700_000_000_000_000 + 1000 * seq) + buf)
        put(F.encode_hello(dict(boot_id=7, seq=0), dict(zero=wired.zero.tolist() + [2048] * 5,
                                                        dir=wired.dir.tolist() + [1] * 5)))
        for k in range(len(q)):
            ok = ALL & ~(1 << 2) if k == 100 else ALL
            x, y, yaw = wired.step(q[k], quat[k], load[k], ok=ok)
            t = dict(boot_id=7, t_boot_us=100_000 * k)
            put(F.encode_event(dict(t, seq=seq), dict(
                code=F.EV_ODOM, a=round(scale * 1e6 * x), b=round(1e6 * y),
                text=f"yaw_urad {round(1e6 * yaw)} share_pm 500 ticks {k + 1} held {wired.held}")))
            joints = [dict(bus=b, flags=F.JF_FB_OK if ok >> b & 1 else 0, pos=int(wired.pos[b]), load=int(wired.reg60[b]))
                      for b in range(12)]
            put(F.encode_tick(dict(t, seq=seq + 1), dict(flags=F.TF_FB_READ | F.TF_IMU_VALID, imu_age_us=2000,
                                                         quat=[float(v) for v in quat[k]], joints=joints)))
            seq += 2
        path.write_bytes(R.FILE_MAGIC + b"{}\n" + b"".join(rows))
        return O.compare(R.load(str(path)))
    r, = session(tmp_path / "good.frec", 1.0)
    assert (r["n"], r["ticks"], r["held"]) == (len(q), len(q), 1)
    assert r["fw"][0] > 0.15 and r["off_mm"] < 0.1 and r["off_deg"] < 0.01
    assert O.main([str(tmp_path / "good.frec")]) == 0 and "held 1 of" in capsys.readouterr().out
    wired.reset()
    r, = session(tmp_path / "bad.frec", 1.1)
    assert r["off_mm"] > 10


def test_a_silent_servo_holds_the_pose(wired):
    _, q, quat, load = _recorded_walk()
    for k in range(150):
        at = wired.step(q[k], quat[k], load[k])
    held = wired.step(q[150], quat[150], load[150], ok=ALL & ~(1 << 6))
    assert wired.held == 1 and (held == at).all()
    assert (wired.step(q[151], quat[151], load[151]) != at).any() and wired.held == 1
