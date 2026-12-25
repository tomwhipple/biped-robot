"""bipedd over a serial line (issue #395): the real binary with --board-uart, link/link_twin.py --pty
as the board's UART0 on a pseudo-terminal, a bus namespace of its own. No real serial port is opened.

The twin plays what the firmware's link task does on UART0 (link_task.cpp, linkproto/framing.h): it
splits command frames from CLI lines by the firmware's rule, beacons only while armed (the classic
31 B frame) until a commander frame arrives, then beacons that commander in every mode with the
blocks it asked for, and puts text on the same wire (a boot banner, CLI replies, `say`).
"""
from __future__ import annotations

import os
import time

from conftest import ARM, ENABLE, REQUEST, start_bipedd, stop_bipedd, wait_for
from test_bipedd import JOINTS, arm, mark, sensor, wait_beacons


def test_serial_benched_board_on_the_bus(make_rig):
    """A benched board with no commander says nothing on the wire; bipedd registers with one stand
    frame, and from then on the benched board's beacon, power block and bench diagnostic included,
    is on the bus. Text on the wire is logged, not mistaken for frames."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    st = wait_beacons(rig)
    assert st.mode == "BENCH"
    assert [a.name for a in st.actuators] == JOINTS
    assert sensor(st, "pack").valid and abs(sensor(st, "pack").value - 11.4) < 1e-3
    assert sensor(st, "up_x").valid and sensor(st, "vbat").valid
    assert "CAL_OK" in st.flags and "ARMED" not in st.flags and "NO_BOARD" not in st.flags
    info = bus.wait("info", lambda i: i.firmware_version == "link v2")
    assert info.limits["board"] == twin.board
    frames = twin.frames()
    assert frames and frames[0]["len"] == 14 and frames[0]["flags"] == REQUEST   # the registration
    assert all("error" not in f for f in frames), frames

    # text on the wire between beacons: logged as the board's, the beacons go on
    t = mark()
    twin.control("say balance ARMED -- policy stand")
    twin.control("batt 1")
    bus.wait_event("BATT_WARN", since=t)
    wait_for(lambda: "board: balance ARMED -- policy stand" in rig.d.log_text(), 5, "the board's text in the log")
    time.sleep(1.0)
    assert not bus.events("NO_LINK", since=t)
    assert len(twin.frames()) == 1, twin.frames()   # beacons flowing: no second registration

    rc = stop_bipedd(rig.d)
    rig.d.checked = False
    assert rc == 0
    s = rig.d.stats()
    assert s["register"] == 1 and s["beacons"] >= 5, s
    assert all(s[k] == 0 for k in ("length", "magic", "version", "crc", "state", "sender")), s


def test_serial_drive_extended_frames(make_rig):
    """Armed over the serial line: intents with an extended channel go out as 24 B frames the
    board's demux takes whole, and the beacon carries the joints it asked for."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    t = arm(rig)
    t1 = mark()
    for _ in range(30):
        bus.intent("alice", arm=1, vx=0.2, vy=0.1)
        time.sleep(0.05)
    st = bus.state(t1, lambda s: s.mode == "LIVE")
    assert all(a.has_measured for a in st.actuators)
    frames = twin.frames(since=t1)
    ext = [f for f in frames if f["len"] == 24]
    assert len(ext) >= 20, frames
    assert all("error" not in f for f in frames), frames
    for f in ext:
        assert f["flags"] & (ARM | ENABLE) == ARM | ENABLE
        assert abs(f["vy"] - 0.1) < 2e-3 and abs(f["vx"] - 0.2) < 2e-3
    # every frame the twin recorded since the take decoded: nothing was split or glued to text
    assert all("seq" in f for f in twin.frames(since=t))
    # disarm: BENCH again, beacons go on while benched
    t2 = mark()
    bus.intent("alice", arm=0)
    bus.wait_event("BENCHED", since=t2)
    wait_beacons(rig, lambda s: s.mode == "BENCH", since=t2)
    time.sleep(1.0)
    assert bus.state(time.monotonic() - 0.5, lambda s: s.mode == "BENCH")
    assert not bus.events("NO_LINK", since=t)


def test_serial_armed_board_classic_beacon_adopted(make_rig):
    """A board armed from its tether, no commander yet: only the classic 31 B beacon is on the wire.
    bipedd hears it and adopts ARM high, so it sends nothing unprompted; the holder's first frame
    makes it the commander and the beacon grows the blocks it asks for."""
    rig = make_rig("--boot-armed", pty=True)
    twin, bus = rig.twin, rig.bus
    st = wait_beacons(rig)
    assert st.mode == "STAND"
    assert not sensor(st, "pack").valid and not any(a.has_measured for a in st.actuators)
    time.sleep(3.0)
    assert twin.frames() == []                # armed (adopted): no registration
    t = rig.bus.take_and_wait("alice")
    bus.intent("alice", arm=1)                # the recorded first value: no edge
    st = bus.state(t, lambda s: sensor(s, "pack").valid and all(a.has_measured for a in s.actuators))
    assert st.mode in ("STAND", "LIVE")
    f = twin.frames()[0]
    assert f["flags"] & ARM and f["flags"] & REQUEST == REQUEST


def test_leg_odometry_frames(make_rig):
    """A LEG_ODOM=1 board (#88): its pose frames are counted, not bad datagrams, and are no text on the bus; the
    beacons go on. On UART0 they come once somebody types `stat odom tether on`; on UDP they come unasked."""
    rig = make_rig("--leg-odom", pty=True)
    wait_beacons(rig)
    t = rig.bus.take_and_wait("alice")
    time.sleep(0.5)
    assert "leg odometry" not in rig.d.log_text()
    rig.bus.cli("alice", "stat odom tether on", 1)
    wait_for(lambda: "leg odometry: the board sends its pose, epoch " in rig.d.log_text(), 5, "the pose's first frame")
    time.sleep(1.0)
    assert not rig.bus.events("NO_LINK", since=t)
    assert not [ln for ln in rig.d.log_text().splitlines() if "board: " in ln and "BO" in ln.split("board: ", 1)[1]]
    udp = make_rig("--leg-odom")
    wait_beacons(udp)
    wait_for(lambda: "leg odometry: the board sends its pose, epoch " in udp.d.log_text(), 5, "the pose over UDP")
    time.sleep(0.5)
    for r in (rig, udp):
        assert stop_bipedd(r.d) == 0
        r.d.checked = False
        s = r.d.stats()
        assert s["poses"] >= 4 and s["beacons"] >= s["poses"], s
        assert all(s[k] == 0 for k in ("length", "magic", "version", "crc", "state", "sender")), s


def test_serial_hang_up_and_back(make_rig, tmp_path):
    """The board's device hangs up (the pty's master closes, as a USB adapter unplugged): bipedd says
    so, keeps running, opens the device again once it is back and hears the new board."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t = mark()
    twin.close()
    bus.wait_event("NO_LINK", since=t)
    wait_for(lambda: "hung up" in rig.d.log_text(), 5, "the hang-up in the log")
    assert rig.d.proc.poll() is None
    back = make_rig.twin(name="twin2", pty=True, uart=twin.uart)
    t2 = mark()
    bus.wait_event("LINK_OK", since=t2, timeout=15)
    assert "open again" in rig.d.log_text()
    assert back.frames()[0]["len"] == 14      # registered with the new board


def test_serial_settings(tmp_path):
    """--board and --board-uart are one link or the other; so are board_host and board_uart; a bad
    device path or a device that is not there stops the start. Every device here is a path under
    tmp_path that no start gets as far as opening, or a plain file."""
    dev = str(tmp_path / "board.pty")
    d = start_bipedd(tmp_path, args=["--board", "127.0.0.1", "--board-uart", dev],
                     wait_bus=False, name="both")
    assert d.proc.wait(15) == 2
    d.log_fh.close()
    assert "one link only" in d.log_text()
    d = start_bipedd(tmp_path, conf=f"board_host = 127.0.0.1\nboard_uart = {dev}\n",
                     wait_bus=False, name="conf")
    assert d.proc.wait(15) == 1
    d.log_fh.close()
    assert "board_host and board_uart are both set" in d.log_text()
    d = start_bipedd(tmp_path, args=["--board-uart", "serial0"], wait_bus=False, name="rel")
    assert d.proc.wait(15) == 2
    d.log_fh.close()
    missing = tmp_path / "no-such-device"
    d = start_bipedd(tmp_path, conf=f"board_uart = {missing}\n", wait_bus=False, name="missing")
    assert d.proc.wait(15) == 1
    d.log_fh.close()
    assert f"cannot open {missing}" in d.log_text()
    plain = tmp_path / "plain-file"
    plain.write_text("")
    d = start_bipedd(tmp_path, args=["--board-uart", str(plain)], wait_bus=False, name="plain")
    assert d.proc.wait(15) == 1
    d.log_fh.close()
    assert "not a serial device" in d.log_text()
    assert os.path.exists(plain)
