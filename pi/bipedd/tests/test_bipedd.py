"""bipedd end to end: the real binary, link/link_twin.py as the board on loopback, a bus namespace
of its own. Each test asserts on the wire (what the twin received, --record) as well as on the bus.

Timing on a loaded machine (the gate runs these in parallel, beside nine other gates): assertions are
counts and orders; waits are generous and only bound how long a failure takes; a stall of 100 ms in
any process, the twin's included, must not fail a test. So a gap between two frames is measured with
the kernel's arrival stamps (sent_gaps), which a late twin does not move: on loopback they are
bipedd's send times. The twin's own `t` (when its loop read the frame) serves only for windows and
lower bounds.
"""
from __future__ import annotations

import subprocess
import sys
import time

import pytest

import robo_v1_pb2 as pb
from conftest import ARM, ENABLE, ESTOP, HOME, REQUEST, STOP, start_bipedd, stop_bipedd, wait_for

JOINTS = ["R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "L_hip_roll", "L_hip_pitch", "L_knee",
          "L_ankle", "R_hip_yaw", "L_hip_yaw", "R_ankle_roll", "L_ankle_roll", "neck_yaw",
          "R_shoulder", "R_elbow", "L_shoulder", "L_elbow"]


def flags_of(frames):
    return [f["flags"] for f in frames]


def sent_at(f) -> float:
    """When the frame reached the twin's socket: the kernel's stamp (t_rx, link_twin.py --record).
    Only differences between two of these mean anything (CLOCK_REALTIME, not the tests' clock)."""
    if "t_rx" not in f:
        assert not sys.platform.startswith("linux"), "the twin recorded no kernel arrival time"
        pytest.skip("no kernel arrival times on this system: gaps between frames cannot be measured")
    return f["t_rx"]


def sent_gaps(frames) -> list[float]:
    return [sent_at(b) - sent_at(a) for a, b in zip(frames, frames[1:])]


def mark() -> float:
    """A time between what went before and what comes next, as the twin's record sees it: the twin
    reads its socket once a 20 ms tick, so a frame sent just before now may be recorded after."""
    time.sleep(0.2)
    return time.monotonic()


def wait_beacons(rig, pred=lambda s: s.mode != "NO_LINK", since=0.0, timeout=10.0):
    return rig.bus.state(since, pred, timeout)


def arm(rig, cid="alice"):
    """Take control and arm the twin through the arm channel's edges, once beacons flow (so no
    registration frame falls after the take). Returns the take's time."""
    wait_beacons(rig)
    t = rig.bus.take_and_wait(cid)
    rig.bus.intent(cid, arm=0)            # recorded: never an edge
    rig.bus.intent(cid, arm=1)            # 0 -> 1: arms
    rig.bus.wait_event("ARMED", since=t)
    wait_beacons(rig, lambda s: s.mode not in ("BENCH", "NO_LINK"), since=t)
    return t


def sensor(state, name):
    return next(s for s in state.sensors if s.name == name)


# ---- no board --------------------------------------------------------------------------------------

def test_no_board_sends_nothing(make_rig, tmp_path):
    # A twin on the port a stray default would use: board_host empty, board_port its port.
    twin = make_rig.twin()
    rig = make_rig(board=False, conf=f"board_host =\nboard_port = {twin.port}\n")
    bus = rig.bus
    ev = bus.wait_event("NO_BOARD")
    assert "no board address" in ev.text
    info = bus.wait("info")
    assert info.kind == "biped" and info.robot_id == "biped" and info.simulated
    assert info.limits["board"] == "none" and info.firmware_version == ""
    st = bus.state(pred=lambda s: s.mode == "NO_LINK")
    assert "NO_BOARD" in st.flags and len(st.actuators) == 17
    assert not any(a.has_measured or a.active for a in st.actuators)
    bus.wait("control/state")
    # control, intents, a home and a stop: the lease works, the wire stays empty
    bus.take_and_wait("alice")
    for _ in range(20):
        bus.intent("alice", vx=0.3, arm=1)
        time.sleep(0.02)
    bus.intent("alice", arm=0)
    bus.home("alice")
    bus.wait_event("HOME_TIMEOUT")
    bus.stop("bob")
    bus.wait_event("STOP")
    time.sleep(3.0)
    assert not bus.events("NO_LINK")      # NO_BOARD says it; NO_LINK is for a silent board
    assert twin.frames(silent=True) == []
    rc = stop_bipedd(rig.d)
    rig.d.checked = False
    assert rc == 0
    s = rig.d.stats()
    assert all(s[k] == 0 for k in ("intent", "stand", "register", "stop", "home")), s
    assert s["relayed"] == 21


# ---- registration ----------------------------------------------------------------------------------

@pytest.mark.parametrize("fault", ["silence", "mute"])
def test_registration_only_while_silent(make_rig, fault):
    """ARM low: with no beacon, a registration frame at most every 2 s, out of reach (`silence`:
    frames dropped) or on a one-way link (`mute`: frames arrive, no beacon comes back)."""
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    st = wait_beacons(rig)
    assert st.mode == "BENCH"
    assert [a.name for a in st.actuators] == JOINTS
    assert all(a.has_measured and a.active for a in st.actuators)
    assert sensor(st, "pack").valid and abs(sensor(st, "pack").value - 11.4) < 1e-3
    assert abs(st.pack_v - 11.4) < 1e-3
    assert sensor(st, "up_x").valid and sensor(st, "vbat").valid and not sensor(st, "rail").valid
    assert "CAL_OK" in st.flags and "ARMED" not in st.flags
    assert bus.wait("info", lambda i: i.firmware_version == "link v2").limits["board"] == twin.board
    time.sleep(4.0)                       # beacons flowing: nothing more
    frames = twin.frames()
    assert len(frames) == 1, frames
    f = frames[0]
    assert f["len"] == 14 and f["flags"] == REQUEST   # a stand: ENABLE off, ARM 0 (no beacon yet)

    # no beacon for 5 s: NO_LINK, then a registration frame at most every 2 s
    t0 = time.monotonic()
    twin.control(f"{fault} 5")
    ev = bus.wait_event("NO_LINK", since=t0)
    assert twin.board in ev.text
    assert bus.state(t0, lambda s: s.mode == "NO_LINK")
    bus.wait_event("LINK_OK", since=t0, timeout=15)
    t1 = time.monotonic()
    regs = twin.frames(since=t0, until=t1, silent=True)
    assert 1 <= len(regs) <= 3, regs
    assert all(r["flags"] == REQUEST for r in regs)
    gaps = sent_gaps(regs)
    assert all(g >= 1.95 for g in gaps), gaps
    time.sleep(3.0)
    assert twin.frames(since=t1 + 0.5) == []


def test_armed_and_unheard_sends_nothing_then_benches(make_rig):
    """ARM held through this daemon, nobody in control, and a one-way link (frames would arrive,
    no beacon comes back): nothing goes out, so the robot's own watchdog relaxes it. After the
    arm-silence time the daemon takes the robot as limp (BENCHED, no frame), and only then
    registers, ARM low. The robot, in RELAX all along, never gets a frame that would put torque
    back on; the ARM-low frame benches it."""
    rig = make_rig(args=["--arm-silent-ms", "7000"])     # > the twin's RELAX_MS (5 s)
    twin, bus = rig.twin, rig.bus
    assert bus.wait("info").limits["arm_silent_ms"] == "7000"
    arm(rig)
    t0 = mark()
    bus.release("alice")
    bus.wait_event("CONTROL_RELEASED", since=t0)
    t1 = mark()
    assert len(twin.frames(since=t0, until=t1)) == 1      # the release's stand frame, ARM held
    t_mute = time.monotonic()             # before the mute: a stall after it cannot move this later
    twin.control("mute 30")
    bus.wait_event("NO_LINK", since=t_mute)
    ev = bus.wait_event("BENCHED", since=t_mute, timeout=20)
    assert "no beacon and no command" in ev.text and "limp" in ev.text
    st = bus.state(time.monotonic(), lambda s: s.mode == "NO_LINK")
    assert "ARMED" not in st.flags
    wait_for(lambda: twin.frames(since=t1), 10, "the registration frame")
    first = twin.frames(since=t1)[0]
    # nothing at all from the release until the arm-silence time (7 s) had passed: the last beacon
    # came at most a beacon period (0.1 s) before t_mute, plus a stall of the twin's; the 2 s of
    # registration, or the twin's 5 s RELAX, would be far below this
    assert first["t"] >= t_mute + 6.6, (first["t"] - t_mute)
    assert first["flags"] == REQUEST and first["len"] == 14          # a stand, ARM low
    # The twin went STAND, then RELAX (torque off) by its own watchdog, and stayed there until
    # that frame benched it: no torque-on in between.
    at = twin.state_at(first["t"] - 0.03)
    assert at is not None and at["state"] == "RELAX" and not at["torque"], at
    went = twin.states(since=t1, until=first["t"] - 0.03)
    assert "RELAX" in [s["state"] for s in went], went
    assert {s["state"] for s in went} <= {"STAND", "RELAX"}, went
    relaxed = next(i for i, s in enumerate(went) if s["state"] == "RELAX")
    assert not any(s["torque"] for s in went[relaxed:]), went
    wait_for(lambda: any(s["state"] == "BENCH" for s in twin.states(since=first["t"] - 0.05)), 5,
             "the twin benched by the ARM-low frame")
    assert not any(s["torque"] for s in twin.states(since=first["t"] - 0.05))
    # then registration as for any disarmed daemon: ARM low, at most every 2 s
    time.sleep(4.5)
    regs = twin.frames(since=t1)
    assert 2 <= len(regs) <= 4 and all(r["flags"] == REQUEST for r in regs), regs
    gaps = sent_gaps(regs)
    assert all(g >= 1.95 for g in gaps), gaps
    # beacons back: no more frames
    twin.control("mute 0")
    t2 = time.monotonic()
    bus.wait_event("LINK_OK", since=t2)
    t3 = mark()
    time.sleep(3.0)
    assert twin.frames(since=t3) == []


def test_holder_streaming_to_an_unheard_robot(make_rig):
    """ARM held and a holder streaming intents to a one-way link: exactly one frame per intent,
    no registration frame between them, and no arm-silence drop (frames are going out)."""
    rig = make_rig(args=["--arm-silent-ms", "2000"])
    twin, bus = rig.twin, rig.bus
    t_take = arm(rig)
    twin.control("mute 30")
    t0 = mark()
    n = 150
    for _ in range(n):
        bus.intent("alice", vx=0.3, arm=1)
        time.sleep(0.03)                    # 4.5 s: longer than the arm-silence and register times
    t1 = mark()
    f = twin.frames(since=t0, until=t1)
    assert len(f) == n, len(f)
    assert all(x["flags"] & ENABLE and x["flags"] & ARM for x in f)
    assert not bus.events("BENCHED", since=t_take)
    assert "ARMED" in bus.state(time.monotonic()).flags


# ---- intents -----------------------------------------------------------------------------------------

def test_one_frame_per_relayed_intent(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    t_arm = arm(rig)
    n = 300
    t0 = mark()
    for i in range(n):
        bus.intent("alice", vx=0.1 + 0.5 * (i % 2), wz=0.2, arm=1)
        if i % 3 == 0:
            bus.intent("mallory", vx=0.7)            # not the holder: dropped
        time.sleep(0.01)
    time.sleep(1.0)
    t1 = time.monotonic()
    frames = twin.frames(since=t0, until=t1)
    rc = stop_bipedd(rig.d)
    rig.d.checked = False
    assert rc == 0
    s = rig.d.stats()
    mark()
    sent = twin.frames(since=t_arm)
    # every frame since the take is an intent's (beacons flow: no registration)
    assert s["intent"] == s["relayed"] == 2 + len(frames), (s, len(frames))
    assert len(frames) >= n * 0.98                # zenoh may drop under congestion; the twin may not
    assert all(f["flags"] & ENABLE and f["flags"] & ARM and f["flags"] & REQUEST == REQUEST
               for f in frames)
    assert all(f["len"] == 14 for f in frames)    # vx and wz only: the classic frame
    assert {round(f["vx"], 3) for f in frames} == {0.1, 0.6}
    # the shutdown's stand frame (the lease was held): the one frame after them
    assert len(sent) == 2 + len(frames) + 1 and not sent[-1]["flags"] & ENABLE


def test_extended_channels_and_held_crouch(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    arm(rig)
    t0 = mark()
    bus.intent("alice", crouch=0.5, vy=0.2)    # crouch clamps to the envelope's floor (1.0 here)
    bus.intent("alice", foot_dz=0.2, lift=1)    # foot_dz clamps to 0.05
    bus.intent("alice", vx=0.0004)              # under a milli-unit: a stand
    wait_for(lambda: len(twin.frames(since=t0)) >= 3, 5, "three frames")
    a, b, c = twin.frames(since=t0)[:3]
    assert a["len"] == 24 and a["flags"] & ENABLE and abs(a["vy"] - 0.2) < 1e-3
    assert b["len"] == 24 and abs(b["foot_dz"] - 0.05) < 1e-3 and b["lift"] == 1.0
    assert c["len"] == 14 and not c["flags"] & ENABLE and c["flags"] & ARM


def test_arm_rule(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig, lambda s: s.mode == "BENCH")
    t0 = bus.take_and_wait("alice")
    bus.intent("alice", arm=1)                # first value after a take: recorded, no edge
    time.sleep(1.0)
    assert bus.state(time.monotonic()).mode == "BENCH"
    f = twin.frames(since=t0)
    assert len(f) == 1 and not f[0]["flags"] & ARM
    assert not bus.events("ARMED")
    bus.intent("alice", arm=0)                # 1 -> 0: the level was already 0
    bus.intent("alice", arm=1)                # 0 -> 1: arms
    ev = bus.wait_event("ARMED", since=t0)
    assert "alice" in ev.text
    wait_beacons(rig, lambda s: s.mode not in ("BENCH", "NO_LINK") and "ARMED" in s.flags, since=t0)
    t1 = mark()
    bus.intent("alice", arm=0)                # 1 -> 0: benches
    bus.wait_event("BENCHED", since=t1)
    wait_beacons(rig, lambda s: s.mode == "BENCH" and "ARMED" not in s.flags, since=t1)

    # Taking control of a robot that is armed must not bench it: arm, release, take again with
    # arm=0 in the first intent.
    bus.intent("alice", arm=1)
    bus.wait_event("ARMED", since=t1)
    wait_beacons(rig, lambda s: s.mode not in ("BENCH", "NO_LINK"), since=time.monotonic())
    t2 = mark()
    bus.release("alice")
    bus.wait_event("CONTROL_RELEASED", since=t2)
    t3 = mark()
    bus.take_and_wait("bob")
    for _ in range(10):
        bus.intent("bob", arm=0)
        time.sleep(0.05)
    time.sleep(0.5)
    since_take = twin.frames(since=t3)
    assert len(since_take) == 10 and all(f["flags"] & ARM for f in since_take)
    st = bus.state(time.monotonic())
    assert st.mode != "BENCH" and "ARMED" in st.flags
    assert len(twin.frames(since=t2, until=t3)) == 1     # the release's stand frame


def test_restart_under_an_armed_robot_adopts_it(make_rig, tmp_path):
    """A bipedd that starts while the board beacons to this host (its predecessor's) adopts the
    robot's ARM level: its first frame does not bench it."""
    rig = make_rig()
    twin = rig.twin
    arm(rig)
    t0 = mark()
    rig.bus.release("alice")
    rig.bus.wait_event("CONTROL_RELEASED", since=t0)
    assert stop_bipedd(rig.d) == 0
    rig.d.checked = False
    d2 = make_rig.daemon(twin, name="second")
    assert d2.bus is not None
    st = d2.bus.state(pred=lambda s: s.mode != "NO_LINK")
    assert st.mode != "BENCH" and "ARMED" in st.flags      # adopted from the beacon
    t1 = d2.bus.take_and_wait("bob")
    d2.bus.intent("bob", arm=0)
    time.sleep(1.0)
    f = twin.frames(since=t1)
    assert len(f) == 1 and f[0]["flags"] & ARM
    assert d2.bus.state(time.monotonic()).mode != "BENCH"
    assert "adopted ARM=1" in d2.log_text()


# ---- stop ------------------------------------------------------------------------------------------

def test_stop_from_a_bystander(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    arm(rig)
    for _ in range(5):
        bus.intent("alice", vx=0.3, arm=1)
        time.sleep(0.05)
    t0 = mark()
    bus.stop("bob", "hand on the switch")
    ev = bus.wait_event("STOP", since=t0)
    assert "bob" in ev.text and "hand on the switch" in ev.text
    bus.wait("control/state", lambda m: m.stopped and m.holder_id == "alice", since=t0)
    st = wait_beacons(rig, lambda s: s.mode == "BENCH" and "DISARMED_STOP" in s.flags, since=t0)
    assert "STOPPED" in st.flags and "ARMED" not in st.flags
    bus.wait_event("BENCHED", since=t0)
    # the burst: 100 frames, each at least 10 ms after the one before as sent, so at least 0.99 s
    # (a late frame pushes the rest back, never squeezes them); then nothing more
    wait_for(lambda: len(twin.frames(since=t0)) >= 100, 10, "the whole stop burst")
    time.sleep(0.5)
    burst = twin.frames(since=t0)
    assert len(burst) == 100, len(burst)
    for f in burst:
        assert f["flags"] & STOP and f["flags"] & ESTOP
        assert not f["flags"] & (ARM | ENABLE) and f["len"] == 14
    gaps = sent_gaps(burst)
    assert min(gaps) >= 0.0085, sorted(gaps)[:5]     # bipedd counts whole ms: 10 may measure 9.x
    assert sent_at(burst[-1]) - sent_at(burst[0]) >= 0.98
    # latched: the holder's intents go nowhere until a new take
    t1 = time.monotonic()
    for _ in range(20):
        bus.intent("alice", vx=0.3, arm=1)
        time.sleep(0.02)
    time.sleep(0.5)
    assert twin.frames(since=t1) == []
    t2 = bus.take_and_wait("alice")
    bus.intent("alice", arm=1)                        # recorded after the take
    wait_for(lambda: twin.frames(since=t2), 5, "a frame after the take")
    f = twin.frames(since=t2)
    assert len(f) == 1 and not f[0]["flags"] & (ARM | ENABLE | STOP)


# ---- home ------------------------------------------------------------------------------------------

def test_home(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    arm(rig)
    t0 = mark()
    bus.home("alice")
    bus.wait_event("HOME", since=t0)
    # The twin homes as the firmware does: HOME_PENDING for the slew (2.5-8 s) and the hips' play
    # take-up (4.1 s), then DISARMED_HOME. That outlasts the lease (3 s without an intent), so the
    # holder keeps it as a console does, with intents that count as heartbeats while the Home is
    # pending and are not relayed.
    end = time.monotonic() + 15
    while not bus.events("HOMED", since=t0):
        assert time.monotonic() < end, "no HOMED within 15 s"
        bus.intent("alice")
        time.sleep(0.5)
    ev = bus.wait_event("HOMED", since=t0)
    assert "DISARMED_HOME" in ev.text
    st = bus.state(t0, lambda s: s.at_home)
    assert st.mode == "BENCH" and "ARMED" not in st.flags
    wait_for(lambda: len(twin.frames(since=t0)) >= 9, 10, "the home hold and its falling frame")
    time.sleep(0.5)
    f = twin.frames(since=t0)
    # The home hold and its falling frame. A heartbeat that crossed the verdict on its way is
    # relayed as an intent after it -- HOME and ARM low.
    assert len(f) in (9, 10), flags_of(f)
    assert all(not x["flags"] & (HOME | ARM) for x in f[9:]), flags_of(f)
    f = f[:9]
    assert all(x["flags"] & HOME and not x["flags"] & (ARM | ENABLE) for x in f[:8])
    assert not f[8]["flags"] & HOME and not f[8]["flags"] & ARM
    # The firmware's control loop takes the latest frame from a one-deep mailbox once a 20 ms tick
    # (link_rules.hpp, Sequencer): every frame, the falling one included, must come at least
    # kHomeFrameMs (50 ms) after the one before as sent, late or not, so each is seen at a tick.
    gaps = sent_gaps(f)
    assert min(gaps) >= 0.048, gaps                   # bipedd counts whole ms: 50 may measure 49.x
    # a home benches and never arms: the arm channel's next value is only recorded
    t1 = time.monotonic()
    bus.intent("alice", arm=1)
    time.sleep(0.5)
    assert not twin.frames(since=t1)[0]["flags"] & ARM
    # not the holder
    bus.home("mallory")
    assert "mallory" in bus.wait_event("HOME_DENIED", since=t1).text


def test_home_without_an_answer(make_rig):
    rig = make_rig("--deaf-home", args=["--home-timeout-ms", "3000"])
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    bus.take_and_wait("alice")
    t0 = time.monotonic()
    bus.home("alice")
    bus.wait_event("HOME", since=t0)
    # intents while the home is pending keep the lease but are not relayed
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        bus.intent("alice", vx=0.3)
        time.sleep(0.05)
    ev = bus.wait_event("HOME_TIMEOUT", since=t0, timeout=10)
    assert "no verdict" in ev.text
    t1 = time.monotonic()
    assert len(twin.frames(since=t0, until=t1)) == 9         # the home hold alone
    assert not bus.events("CONTROL_EXPIRED", since=t0)
    bus.intent("alice", vx=0.3)
    wait_for(lambda: twin.frames(since=t1), 5, "a frame after the timeout")


# ---- release, expiry, pre-emption ------------------------------------------------------------------

def _drive(bus, cid, n=10):
    for _ in range(n):
        bus.intent(cid, vx=0.3, arm=1)
        time.sleep(0.03)


def test_release_sends_one_stand(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    arm(rig)
    _drive(bus, "alice")
    time.sleep(0.3)
    t0 = time.monotonic()
    bus.release("alice")
    bus.wait_event("CONTROL_RELEASED", since=t0)
    time.sleep(3.0)
    f = twin.frames(since=t0)
    assert len(f) == 1 and not f[0]["flags"] & ENABLE and f[0]["flags"] & ARM and f[0]["len"] == 14


def test_expiry_sends_one_stand(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    arm(rig)
    _drive(bus, "alice")
    t0 = time.monotonic()
    ev = bus.wait_event("CONTROL_EXPIRED", since=t0, timeout=10)
    assert "alice" in ev.text
    time.sleep(2.5)
    # past the last intent's own frame, even if bipedd and the twin each ran 100 ms late; the
    # expiry's stand comes 3 s after that intent
    f = twin.frames(since=t0 + 1.0)
    assert len(f) == 1 and not f[0]["flags"] & ENABLE and f[0]["flags"] & ARM


def test_preemption_sends_one_stand(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    bus.take_and_wait("agent", role=pb.ROLE_AGENT)
    _drive(bus, "agent")
    time.sleep(0.3)
    t0 = time.monotonic()
    bus.take("alice")
    ev = bus.wait_event("CONTROL_TAKEN", since=t0)
    assert "from agent" in ev.text
    time.sleep(2.0)
    f = twin.frames(since=t0)
    assert len(f) == 1 and not f[0]["flags"] & ENABLE


# ---- the board's faults ----------------------------------------------------------------------------

def test_link_lost_and_board_restart(make_rig):
    rig = make_rig(args=["--arm-silent-ms", "3000"])
    twin, bus = rig.twin, rig.bus
    arm(rig)
    t0 = mark()
    bus.release("alice")
    bus.wait_event("CONTROL_RELEASED", since=t0)
    t0 = mark()
    # Out of reach for less than the arm-silence time: NO_LINK, LINK_OK, and with ARM held
    # nothing sent meanwhile.
    twin.control("silence 1.5")
    bus.wait_event("NO_LINK", since=t0)
    bus.wait_event("LINK_OK", since=t0, timeout=10)
    assert twin.frames(since=t0, silent=True) == []
    assert not bus.events("BENCHED", since=t0)
    # A reboot: benched, no verdict, and no commander, so no beacon until a frame comes. With ARM
    # held the daemon sends none; after the arm-silence time it drops its level (BENCHED), then
    # registers ARM low, and the beacon that answers shows the restart.
    t1 = time.monotonic()
    twin.control("restart")
    ev = bus.wait_event("BENCHED", since=t1, timeout=15)
    assert "no beacon and no command" in ev.text
    ev = bus.wait_event("BOARD_RESTART", since=t1, timeout=15)
    assert "restarted" in ev.text
    f = twin.frames(since=t1, silent=True)
    assert f and f[0]["flags"] == REQUEST and f[0]["t"] >= t1 + 2.5, f   # registered, ARM low
    assert all(not x["flags"] & ARM for x in f)
    bus.wait_event("LINK_OK", since=t1, timeout=10)
    states = [e.text for e in bus.events("LINK_STATE", since=t0)]
    assert any(s.endswith("-> BENCH") for s in states), states


def test_fall_battery_servo_and_refusal(make_rig):
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    arm(rig)
    t0 = time.monotonic()
    twin.control("pack 10400")              # first: the level's event carries the pack
    twin.control("batt 1")
    ev = bus.wait_event("BATT_WARN", since=t0)
    assert "10400 mV" in ev.text
    twin.control("servo_err 4")
    ev = bus.wait_event("SERVO_ERR", since=t0)
    assert "R_knee" in ev.text
    st = bus.state(t0, lambda s: not next(a for a in s.actuators if a.name == "R_knee").active)
    assert "SERVO_ERR" in st.flags and "BATT_WARN" in st.flags
    assert abs(sensor(st, "pack").value - 10.4) < 1e-3
    twin.control("fall")
    ev = bus.wait("event", lambda e: e.code == "BENCH_REASON" and "DISARMED_FALL" in e.text, since=t0)
    ev = bus.wait_event("BENCHED", since=t0, timeout=10)
    assert "DISARMED_FALL" in ev.text
    # re-arming without calibration is refused, and says so (the lease may have expired by now)
    twin.control("cal 0")
    t1 = bus.take_and_wait("alice")
    bus.intent("alice", arm=0)
    bus.intent("alice", arm=1)
    bus.wait("event", lambda e: e.code == "BENCH_REASON" and "REFUSED_NO_CAL" in e.text, since=t1)
    st = bus.state(t1, lambda s: "NO_CAL" in s.flags)
    assert st.mode == "BENCH"


# ---- the Pi's low-battery halt ---------------------------------------------------------------------

def halt_events(bus, since=0.0):
    return [r for r in bus.got("event", since) if r.msg.code == "PI_HALT"]


def test_low_battery_raises_the_halt_request_once(make_rig, tmp_path):
    rig = make_rig(args=["--halt-hold-ms", "1000"])
    twin, bus = rig.twin, rig.bus
    info = bus.wait("info", lambda i: i.firmware_version == "link v2")
    assert info.limits["pi_halt"] == "on" and info.limits["halt_hold_ms"] == "1000"
    wait_beacons(rig)
    t0 = mark()
    twin.control("pack 10512")
    twin.control("batt 2")
    ev = bus.wait_event("PI_HALT", since=t0, timeout=10)
    at = halt_events(bus, t0)[0].mono
    assert at - t0 >= 0.9, at - t0                      # held for the hold time first
    assert "LANDING (level 2) for 1000 ms" in ev.text and "pack 10.512 V" in ev.text
    flag = tmp_path / "run" / "halt-request"            # the suite's $RUNTIME_DIRECTORY
    assert "wrote " + str(flag) in ev.text and ev.severity == pb.SEVERITY_WARNING
    lines = flag.read_text().splitlines()
    assert len(lines) == 1 and lines[0] == ev.text.split("; ")[0]
    assert not (tmp_path / "run" / ".halt-request.tmp").exists()
    # at most once per process: SAFE after it, held for twice the time, raises nothing more
    twin.control("batt 3")
    bus.wait_event("BATT_SAFE", since=t0)
    time.sleep(2.5)
    assert len(halt_events(bus, t0)) == 1
    # and nothing about it reached the link: with beacons flowing and nobody holding control,
    # bipedd sent no frame at all
    assert twin.frames(since=t0, silent=True) == []


def test_halt_hold_starts_again_below_landing(make_rig):
    rig = make_rig(args=["--halt-hold-ms", "2000"])
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t0 = mark()
    twin.control("batt 2")
    time.sleep(1.2)
    twin.control("batt 1")                              # below LANDING before the hold is over
    time.sleep(0.4)
    t1 = time.monotonic()
    twin.control("batt 2")
    bus.wait_event("PI_HALT", since=t0, timeout=10)
    assert halt_events(bus, t0)[0].mono - t1 >= 1.8


def test_halt_never_from_a_stale_link(make_rig):
    rig = make_rig(args=["--halt-hold-ms", "2000"])
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t0 = mark()
    twin.control("batt 2")
    time.sleep(0.5)
    twin.control("silence 1.5")                         # no beacon: the level is not seen
    bus.wait_event("NO_LINK", since=t0)
    bus.wait_event("LINK_OK", since=t0, timeout=10)
    t_ok = next(r.mono for r in bus.got("event", t0) if r.msg.code == "LINK_OK")
    # 0.5 s before the silence and 1.5 s of it make the hold time; the hold starts again at the
    # first beacon after the silence
    assert not [r for r in halt_events(bus, t0) if r.mono < t_ok]
    bus.wait_event("PI_HALT", since=t0, timeout=10)
    assert halt_events(bus, t0)[0].mono - t_ok >= 1.8


def test_halt_off_in_the_conf_file(make_rig, tmp_path):
    rig = make_rig(args=["--halt-hold-ms", "1000"], conf="pi_halt = off\n")
    twin, bus = rig.twin, rig.bus
    assert bus.wait("info").limits["pi_halt"] == "off"
    wait_beacons(rig)
    t0 = mark()
    twin.control("batt 3")
    bus.wait_event("BATT_SAFE", since=t0)
    time.sleep(2.5)
    assert halt_events(bus, t0) == []
    assert not (tmp_path / "run" / "halt-request").exists()
    text = rig.d.log_text()
    assert "low-battery halt is off" in text and "but pi_halt = off" in text


def test_halt_without_a_runtime_directory_writes_nothing(make_rig, tmp_path):
    xdg = tmp_path / "xdg"
    xdg.mkdir()
    rig = make_rig(args=["--halt-hold-ms", "1000"],
                   env_set={"RUNTIME_DIRECTORY": None, "XDG_RUNTIME_DIR": str(xdg)})
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t0 = mark()
    twin.control("batt 2")
    ev = bus.wait_event("PI_HALT", since=t0, timeout=10)
    assert "nothing written" in ev.text
    assert not (xdg / "halt-request").exists() and not (tmp_path / "run" / "halt-request").exists()
    assert sorted(p.name for p in xdg.iterdir()) == [f"bipedd-127.0.0.1-{twin.port}.lock"]


def test_shipped_conf_sets_no_board_and_keeps_the_halt(make_rig):
    from conftest import REPO
    rig = make_rig(board=False, conf=(REPO / "pi" / "biped.conf").read_text())
    bus = rig.bus
    bus.wait_event("NO_BOARD")
    info = bus.wait("info")
    assert info.limits["board"] == "none" and info.limits["pi_halt"] == "on"


# ---- one bipedd per board, settings, signals -------------------------------------------------------

def test_second_bipedd_on_the_same_board_exits_1(make_rig, tmp_path):
    rig = make_rig()
    wait_beacons(rig)
    d2 = make_rig.daemon(rig.twin, name="second", wait_bus=False)
    d2.checked = False
    rc = d2.proc.wait(15)
    assert rc == 1
    assert "another bipedd already commands this board" in d2.log_text()


def test_board_from_the_conf_file(make_rig):
    twin = make_rig.twin()
    rig = make_rig(board=False, conf=f"# the board\nboard_host = 127.0.0.1\nboard_port = {twin.port}\n",
                   args=["--tlm-port", str(twin.tlm_port)])
    wait_beacons(rig)
    assert len(twin.frames()) >= 1


@pytest.mark.parametrize("conf,msg", [("board_hots = x\n", "bad setting: board_hots = x"),
                                      ("board_port = 0\n", "bad setting: board_port = 0")])
def test_bad_conf_exits_1(tmp_path, conf, msg):
    d = start_bipedd(tmp_path, None, conf=conf, wait_bus=False)
    rc = d.proc.wait(15)
    d.log_fh.close()
    assert rc == 1 and msg in d.log_text()


@pytest.mark.parametrize("args", [["--board", "x:99999"], ["--bogus"], ["--tlm-port", "0"]])
def test_bad_arguments_exit_2(tmp_path, args):
    d = start_bipedd(tmp_path, None, args=args, wait_bus=False)
    rc = d.proc.wait(15)
    d.log_fh.close()
    assert rc == 2


def test_version():
    from conftest import BIPEDD_BIN
    out = subprocess.run([str(BIPEDD_BIN), "--version"], capture_output=True, text=True, timeout=10)
    assert out.returncode == 0 and out.stdout.startswith("bipedd ") and "(link v2)" in out.stdout


def test_sigterm_is_clean(make_rig):
    rig = make_rig()
    wait_beacons(rig)
    t0 = time.monotonic()
    rig.bus.take_and_wait("alice")
    rig.bus.intent("alice", vx=0.3)
    rig.d.proc.send_signal(__import__("signal").SIGTERM)
    rig.bus.wait_event("SHUTDOWN", since=t0)
    assert rig.d.proc.wait(10) == 0
    text = rig.d.log_text()
    assert "shutting down" in text and "bipedd: frames " in text
