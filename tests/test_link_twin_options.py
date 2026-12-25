"""link/link_twin.py's options for a commander under test (pi/bipedd's suite): --bind, --ready-file,
--record, --power, --leg-odom and --control. Without them the twin is what it was (tests/test_tui_e2e.py and
the other console tests hold that)."""
import json
import os
import socket
import subprocess
import sys
import time

from conftest import free_udp_ports

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "link"))

import link_twin  # noqa: E402
import protocol as P  # noqa: E402

REQ = P.FLAG_POSE | P.FLAG_ATT | P.FLAG_PWR


def test_fault_commands_parse():
    f = link_twin.Faults()
    assert f.apply("batt 2") and f.batt == 2
    assert f.apply("pack 9800") and f.pack_mv == 9800
    assert f.apply("servo_err 0x4") and f.servo_err == 4
    assert f.apply("cal 0") and f.arm_allowed is False
    assert f.apply("fall") and f.fall
    assert f.apply("restart") and f.restart
    assert f.apply("silence 0.5") and f.silent_until > time.monotonic()
    assert f.apply("mute 0.5") and f.mute_until > time.monotonic()
    assert f.apply("")
    for bad in ("batt", "batt x", "pack -1", "cal 2", "silence -1", "mute -1", "mute", "bogus",
                "fall now"):
        assert not f.apply(bad), bad


class Peer:
    def __init__(self, port, tlm):
        self.port = port
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", tlm))
        self.rx.settimeout(0.05)
        self.seq = 1

    def send(self, flags):
        self.rx.sendto(P.encode_command(self.seq, 0.0, 0.0, flags), ("127.0.0.1", self.port))
        self.seq += 1

    def beacons(self, seconds):
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                out.append(P.decode_telemetry(self.rx.recv(256)))
            except socket.timeout:
                pass
        return out


def test_record_power_and_control(tmp_path):
    base = free_udp_ports(2)
    port, tlm = base, base + 1
    ready, record = tmp_path / "ready", tmp_path / "rec.jsonl"
    states = tmp_path / "states.jsonl"
    twin = subprocess.Popen(
        [sys.executable, os.path.join(ROOT, "link", "link_twin.py"), "--port", str(port),
         "--tlm-port", str(tlm), "--bind", "127.0.0.1", "--ready-file", str(ready),
         "--record", str(record), "--state-log", str(states), "--power", "--control", "--quiet"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    peer = Peer(port, tlm)

    def control(line):
        twin.stdin.write((line + "\n").encode())
        twin.stdin.flush()

    try:
        end = time.monotonic() + 10
        while not ready.exists():
            assert time.monotonic() < end and twin.poll() is None
            time.sleep(0.02)
        assert ready.read_text().split() == [str(port), str(tlm)]
        peer.send(REQ)
        b = peer.beacons(0.5)
        assert b and b[-1].pwr is not None and b[-1].pwr.pack_mv == 11400 and b[-1].pwr.batt == 0
        assert b[-1].state is P.LinkState.BENCH
        # two lines in one write: both apply
        control("pack 9800\nbatt 2")
        control("servo_err 4")
        b = peer.beacons(0.5)
        assert b[-1].pwr.pack_mv == 9800 and b[-1].pwr.batt == 2 and b[-1].servo_err == 4
        # no PWR asked: no power block, as before
        peer.send(P.FLAG_POSE)
        assert peer.beacons(0.4)[-1].pwr is None
        # out of reach: no beacon, frames recorded as dropped
        control("silence 1.0")
        time.sleep(0.15)
        peer.beacons(0.1)                              # what was on its way before
        peer.send(REQ)
        assert peer.beacons(0.4) == []
        assert peer.beacons(1.0)                       # back, to the last commander
        # a one-way link: the frame arrives (recorded, not silent), no beacon goes out
        control("mute 1.0")
        time.sleep(0.15)
        peer.beacons(0.1)
        peer.send(REQ)
        assert peer.beacons(0.4) == []
        assert peer.beacons(1.0)
        # a reboot: no commander until the next frame, then BENCH with no verdict
        control("restart")
        time.sleep(0.2)
        peer.beacons(0.1)
        assert peer.beacons(0.4) == []
        peer.send(REQ)
        b = peer.beacons(0.4)
        assert b and P.diag_arm_result(b[-1].diag) is P.ArmResult.NONE
        recs = [json.loads(ln) for ln in record.read_text().splitlines()]
        assert [r["flags"] for r in recs] == [REQ, P.FLAG_POSE, REQ, REQ, REQ]
        assert [r["silent"] for r in recs] == [False, False, True, False, False]
        assert all(r["len"] == 14 and "t" in r for r in recs)
        # never armed: one line, benched with torque off
        logged = [json.loads(ln) for ln in states.read_text().splitlines()]
        assert [(s["state"], s["torque"]) for s in logged] == [("BENCH", False)]
    finally:
        twin.terminate()
        twin.wait(5)
        peer.rx.close()


def _receive(rx, seconds):
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            out.append(rx.recv(256))
        except socket.timeout:
            pass
    return out


def _twin(tmp_path, *args):
    base = free_udp_ports(2)
    ready = tmp_path / "ready"
    twin = subprocess.Popen(
        [sys.executable, os.path.join(ROOT, "link", "link_twin.py"), "--port", str(base), "--tlm-port", str(base + 1),
         "--bind", "127.0.0.1", "--ready-file", str(ready), "--control", "--quiet", *args],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    end = time.monotonic() + 10
    while not ready.exists():
        assert time.monotonic() < end and twin.poll() is None
        time.sleep(0.02)
    return twin, Peer(base, base + 1)


def test_leg_odom_on_the_radio(tmp_path):
    """--leg-odom, a LEG_ODOM=1 board: a pose frame behind each beacon, unasked. No pose until the servos were
    read; then one that follows the command; it ages once benched; a restart is a new epoch."""
    twin, peer = _twin(tmp_path, "--leg-odom")
    try:
        peer.send(0)
        got = _receive(peer.rx, 0.6)
        poses = [P.decode_leg_pose(d) for d in got if d[:2] == P.MAGIC_LEG_POSE]
        beacons = [P.decode_telemetry(d) for d in got if d[:2] == P.MAGIC_TLM]
        assert len(beacons) >= 3 and abs(len(poses) - len(beacons)) <= 1 and len(poses) + len(beacons) == len(got)
        assert all(not p.valid and p.x is None for p in poses)
        epoch = poses[0].epoch
        # what a client that predates the frame does with this traffic: it drops it, and has every beacon
        seen = 0
        for d in got:
            try:
                P.decode_telemetry(d)
                seen += 1
            except P.ProtocolError:
                assert d[:2] == P.MAGIC_LEG_POSE
        assert seen == len(beacons)

        for _ in range(20):                                     # 1 s of walking
            peer.send(P.FLAG_ARM | P.FLAG_ENABLE)
            peer.rx.sendto(P.encode_command(peer.seq, 0.3, 0.0, P.FLAG_ARM | P.FLAG_ENABLE), ("127.0.0.1", peer.port))
            peer.seq += 1
            time.sleep(0.05)
        p = [P.decode_leg_pose(d) for d in _receive(peer.rx, 0.15) if d[:2] == P.MAGIC_LEG_POSE][-1]
        assert p.valid and p.epoch == epoch and p.age_ms < 100 and p.t_us > 0 and 0.02 < p.x < 0.6
        peer.send(0)                                            # benched: nothing reads the servos
        p = [P.decode_leg_pose(d) for d in _receive(peer.rx, 0.8) if d[:2] == P.MAGIC_LEG_POSE][-1]
        assert p.valid and p.age_ms > 300
        twin.stdin.write(b"restart\n")
        twin.stdin.flush()
        time.sleep(0.2)
        _receive(peer.rx, 0.1)
        peer.send(0)
        p = [P.decode_leg_pose(d) for d in _receive(peer.rx, 0.4) if d[:2] == P.MAGIC_LEG_POSE][-1]
        assert not p.valid and p.epoch != epoch
    finally:
        twin.terminate()
        twin.wait(5)
        peer.rx.close()


def test_no_leg_odom_no_pose(tmp_path):
    """The default board: beacons and nothing else, which a new client reads as "no odometry"."""
    twin, peer = _twin(tmp_path)
    try:
        peer.send(REQ)
        got = [P.decode_from_robot(d) for d in _receive(peer.rx, 0.5)]
        assert got and all(isinstance(m, P.Telemetry) for m in got)
    finally:
        twin.terminate()
        twin.wait(5)
        peer.rx.close()


def test_stream_demux_is_the_firmwares():
    """--pty's demux (issue #395) splits UART0 as firmware/components/linkproto's Demux does: "BM" at
    the start of a line begins a frame, 14 B when those bytes decode, else 24 B; the rest is lines."""
    d = link_twin.StreamDemux()
    classic = P.encode_command(7, 0.3, 0.0, P.FLAG_ENABLE | REQ)
    ext = None
    for seq in range(100, 200):
        f = P.encode_command(seq, 0.2, 0.1, P.FLAG_ENABLE | REQ, vy=0.1)
        if not link_twin._decodes(f[:P.CMD_LEN]):    # what a stream sender sends (extFrameSplits)
            ext = f
            break
    assert ext is not None and len(ext) == P.CMD_LEN_EXT
    out = d.feed(b"stat\r\n" + ext + b"\n" + classic + b"Bus ok\n" + b"x" * 200)
    assert out[:4] == [("line", b"stat"), ("frame", ext), ("frame", classic), ("line", b"Bus ok")]
    assert out[4] == ("overflow", b"")
    assert P.decode_command(out[1][1]).vy == P.decode_command(ext).vy
    # a 24 B frame whose 14 B prefix decodes is cut there: the rule stream senders avoid
    split = next(f for f in (P.encode_command(s, 0.2, 0.1, P.FLAG_ENABLE, vy=0.1) for s in range(1 << 21))
                 if link_twin._decodes(f[:P.CMD_LEN]))
    d = link_twin.StreamDemux()
    assert d.feed(split[:P.CMD_LEN]) == [("frame", split[:P.CMD_LEN])]


def test_pty_cli_stand_in():
    """--pty's CLI is a stand-in (pi/bipedd's CLI relay tests): `tether` answers with the commander
    and the frames seen, every other line as an unknown one."""
    assert link_twin._cli_reply(b"tether", False, 0) == b"tether: commander no, frames 0\r\n"
    assert link_twin._cli_reply(b"tether", True, 12) == b"tether: commander yes, frames 12\r\n"
    assert link_twin._cli_reply(b"stat", True, 12) == link_twin.CLI_REPLY
