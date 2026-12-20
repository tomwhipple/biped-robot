"""The board's flight records on the bus (robo-control docs/interfaces.md section 13, robo-control#134): the real
bipedd takes each datagram the board's flight recorder sends (UDP, by default 4220) from the board's address only
(the board on UDP) or from anyone, naming each new sender (the board on the UART), and publishes it unparsed on
robot/<id>/flight; a session the lab's logger recorded exports to the .frec the standalone collector would have
written. The sender is frec_sender (tests/frec_sender.cpp: real packets from the firmware's own encoder), which
sends what a test names, and in one test the link twin with --flight, end to end as the sim launches it.
Everything is on loopback: 127.0.0.2 stands for another host on the network.
"""
from __future__ import annotations

import filecmp
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from conftest import BIPEDD_BIN, REPO, free_port, wait_for
from test_bipedd import wait_beacons

FREC_SENDER = BIPEDD_BIN.parent / "frec_sender"
TOOLS = REPO / "tools"


def send_records(tmp: Path, port: int, name: str, *, frm: str = "", ticks: int = 30, boot_id: int = 0x5EED1234,
                 seq0: int = 1, period_ms: int = 5) -> list[bytes]:
    """frec_sender's datagrams to 127.0.0.1:port (a hello, the ticks, two events every ten), as sent."""
    dump = tmp / f"{name}.hex"
    cmd = [str(FREC_SENDER), "--to", f"127.0.0.1:{port}", "--ticks", str(ticks), "--boot-id", str(boot_id),
           "--seq0", str(seq0), "--period-ms", str(period_ms), "--dump", str(dump)]
    if frm:
        cmd += ["--from", frm]
    subprocess.run(cmd, check=True, timeout=30)
    return [bytes.fromhex(line) for line in dump.read_text().split()]


def raw_send(port: int, data: bytes, frm: str = "127.0.0.1") -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind((frm, 0))
        s.sendto(data, ("127.0.0.1", port))


def flight(bus, since: float = 0.0) -> list:
    return bus.msgs("flight", since)


def wait_flight(bus, n: int, since: float = 0.0, timeout: float = 10.0) -> list:
    wait_for(lambda: len(flight(bus, since)) >= n, timeout, f"{n} flight records on the bus")
    time.sleep(0.2)          # and no more
    return flight(bus, since)


def limits(bus, pred=lambda lim: True, since: float = 0.0, timeout: float = 6.0) -> dict:
    return dict(bus.wait("info", lambda i: pred(dict(i.limits)), since=since, timeout=timeout).limits)


def test_records_reach_the_bus_byte_for_byte(make_rig, tmp_path):
    """Each datagram from the board's address is one FlightRecord: every byte, in order, the Pi's receive time as
    source time, the sender named; the first sender is announced; Info.limits counts them."""
    port = free_port()
    rig = make_rig(args=["--flight-port", str(port)])
    bus = rig.bus
    lim = limits(bus)
    assert lim["flight"] == f"udp 127.0.0.1:{port} from 127.0.0.1 (the board)" and lim["flight_port"] == str(port)
    t0_ns, t0 = time.time_ns(), time.monotonic()
    sent = send_records(tmp_path, port, "a")
    t1_ns = time.time_ns()
    assert len(sent) == 1 + 30 + 6 and all(d[:2] == b"FR" for d in sent)
    got = wait_flight(bus, len(sent), since=t0)
    assert [m.data for m in got] == sent
    assert all(m.sender.startswith("127.0.0.1:") for m in got) and len({m.sender for m in got}) == 1
    times = [m.header.source_time_ns for m in got]
    assert times == sorted(times) and t0_ns <= times[0] and times[-1] <= t1_ns + 2_000_000_000
    assert [m.header.seq for m in got] == list(range(1, len(sent) + 1))
    ev = bus.wait_event("FLIGHT_SENDER", since=t0)
    assert ev.severity == pb.SEVERITY_INFO and got[0].sender in ev.text
    lim = limits(bus, lambda lim: lim.get("flight_published") == str(len(sent)), since=t0)
    assert lim["flight_received"] == str(len(sent)) and lim["flight_dropped_size"] == "0"
    assert lim["flight_dropped_sender"] == "0" and lim["flight_publish_failed"] == "0"
    assert lim["flight_sender"] == got[0].sender
    # More from the same board: no second announcement.
    send_records(tmp_path, port, "b", ticks=3, seq0=100)
    wait_flight(bus, len(sent) + 4, since=t0)       # a hello and 3 ticks
    assert len(bus.events("FLIGHT_SENDER", since=t0)) == 1


def test_only_the_boards_address_and_only_records_sized(make_rig, tmp_path):
    """With the board on UDP, another host's datagrams are dropped, counted and announced once (FLIGHT_REFUSED);
    an empty datagram or one longer than the firmware's largest packet is dropped and counted; one of any content up
    to that size is a record, published unparsed (the collector writes it too)."""
    port = free_port()
    rig = make_rig(args=["--flight-port", str(port)])
    bus = rig.bus
    bus.wait("info")
    t0 = time.monotonic()
    stranger = send_records(tmp_path, port, "stranger", frm="127.0.0.2", ticks=5)
    ev = bus.wait_event("FLIGHT_REFUSED", since=t0)
    assert "127.0.0.2:" in ev.text and "127.0.0.1" in ev.text and ev.severity == pb.SEVERITY_WARNING
    raw_send(port, b"")
    raw_send(port, b"x" * 577)
    junk = bytes(range(256)) * 2 + bytes(64)          # 576 bytes, not a record: still taken whole
    raw_send(port, junk)
    got = wait_flight(bus, 1, since=t0)
    assert [m.data for m in got] == [junk]
    lim = limits(bus, lambda lim: lim.get("flight_published") == "1", since=t0)
    assert lim["flight_dropped_sender"] == str(len(stranger)) and lim["flight_dropped_size"] == "2"
    assert lim["flight_received"] == str(len(stranger) + 3)
    assert len(bus.events("FLIGHT_REFUSED", since=t0)) == 1 and len(bus.events("FLIGHT_SENDER", since=t0)) == 1


def test_board_on_the_uart_takes_any_sender_and_names_each(make_rig, tmp_path):
    """With the board on the UART its address on the network is unknown: records come from anyone who reaches the
    socket, each carries its sender, and a sender not heard from before is announced, a second one as a warning.
    flight_from pins one address."""
    port = free_port()
    rig = make_rig(pty=True, args=["--flight-port", str(port), "--flight-bind", "127.0.0.1"])
    bus = rig.bus
    lim = limits(bus)
    assert lim["flight"].startswith(f"udp 127.0.0.1:{port} from anyone")
    t0 = time.monotonic()
    a = send_records(tmp_path, port, "a", ticks=4)
    b = send_records(tmp_path, port, "b", frm="127.0.0.2", ticks=4, boot_id=7)
    got = wait_flight(bus, len(a) + len(b), since=t0)
    assert [m.data for m in got] == a + b
    assert {m.sender.split(":")[0] for m in got[: len(a)]} == {"127.0.0.1"}
    assert {m.sender.split(":")[0] for m in got[len(a):]} == {"127.0.0.2"}
    evs = bus.events("FLIGHT_SENDER", since=t0)
    assert [e.severity for e in evs] == [pb.SEVERITY_INFO, pb.SEVERITY_WARNING]
    assert "127.0.0.1:" in evs[0].text and "127.0.0.2:" in evs[1].text and "127.0.0.1:" in evs[1].text


def test_flight_from_pins_the_sender(make_rig, tmp_path):
    port = free_port()
    rig = make_rig(pty=True, conf="flight_from = 127.0.0.2\nflight_bind = 127.0.0.1\n",
                   args=["--flight-port", str(port)])
    bus = rig.bus
    assert limits(bus)["flight"] == f"udp 127.0.0.1:{port} from 127.0.0.2 (flight_from)"
    t0 = time.monotonic()
    send_records(tmp_path, port, "a", ticks=3)
    b = send_records(tmp_path, port, "b", frm="127.0.0.2", ticks=3)
    got = wait_flight(bus, len(b), since=t0)
    assert [m.data for m in got] == b
    bus.wait_event("FLIGHT_REFUSED", since=t0)


def test_the_link_twins_records_through_bipedd(make_rig, tmp_path):
    """The link twin with --flight (as the biped's launch.sim runs it) is the board: its records, benched (idle
    at 10 Hz, hellos) and then armed (a ctrl record every 50 Hz tick), come from the board's address and reach the
    bus as the twin sent them, byte for byte and none lost."""
    sys.path.insert(0, str(TOOLS))
    import flightrec as F

    port = free_port()
    log = tmp_path / "twin.flight.hex"
    rig = make_rig("--flight", f"127.0.0.1:{port}", "--flight-log", str(log),
                   args=["--flight-port", str(port), "--flight-bind", "127.0.0.1"])
    bus = rig.bus
    assert limits(bus)["flight"] == f"udp 127.0.0.1:{port} from 127.0.0.1 (the board)"
    t0 = time.monotonic()
    wait_flight(bus, 12, since=t0)                     # benched: idle records and a hello
    rig.twin.control("run")                            # the tethered `run`: armed, ctrl records
    wait_for(lambda: sum(F.decode(m.data).get("source") == F.SRC_CTRL for m in flight(bus, t0)) >= 50, 10,
             "50 ctrl records on the bus")
    got = flight(bus, t0)

    def logged() -> list[bytes]:
        return [bytes.fromhex(line) for line in log.read_text().rpartition("\n")[0].split()]

    # The twin logs a record once it has sent it, so the newest can be on the bus before it is in the log (#416).
    wait_for(lambda: got[-1].data in logged(), 5, "the twin's log line for the newest record on the bus")
    sent = logged()
    # The twin sent from its start; bipedd took them from when it was listening: one unbroken run of them.
    i = sent.index(got[0].data)
    assert [m.data for m in got] == sent[i:i + len(got)]
    assert {m.sender.split(":")[0] for m in got} == {"127.0.0.1"}
    pk = [F.decode(m.data) for m in got]
    assert len({p["boot_id"] for p in pk}) == 1
    assert [p["seq"] for p in pk] == list(range(pk[0]["seq"], pk[0]["seq"] + len(pk)))
    kinds = {(p["type"], p.get("source")) for p in pk}
    assert {(F.T_HELLO, None), (F.T_TICK, F.SRC_BENCH_IDLE), (F.T_TICK, F.SRC_CTRL)} <= kinds
    assert any(p["type"] == F.T_EVENT and p["code"] == F.EV_LINK_STATE for p in pk)
    assert bus.events("FLIGHT_REFUSED", since=t0) == []


def test_off(make_rig, tmp_path):
    """flight_port = off (or --flight-port off), no board, or a port another program holds: no listener, Info says
    why, and bipedd runs on."""
    port = free_port()
    rig = make_rig(conf="flight_port = off\n")
    assert limits(rig.bus)["flight"] == "off (flight_port = off)"
    rig = make_rig(conf=f"flight_port = {port}\n", args=["--flight-port", "off"])
    assert limits(rig.bus)["flight"] == "off (flight_port = off)"
    rig = make_rig(board=False, args=["--flight-port", str(port)])
    assert limits(rig.bus)["flight"] == "off (no board)"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as held:
        held.bind(("127.0.0.1", port))
        rig = make_rig(args=["--flight-port", str(port)])
        lim = limits(rig.bus)
        assert lim["flight"].startswith(f"off (cannot bind udp 127.0.0.1:{port}"), lim["flight"]
        wait_beacons(rig)


@pytest.mark.parametrize("arg", ["0", "70000", "on", ""])
def test_bad_flight_port_exits_2(tmp_path, arg):
    r = subprocess.run([str(BIPEDD_BIN), "--flight-port", arg], capture_output=True, text=True, timeout=10,
                       env=dict(os.environ, BIPED_CONF=str(tmp_path / "none.conf")))
    assert r.returncode == 2 and "--flight-port" in r.stderr


# ---- a recorded session to .frec ------------------------------------------------------------------

def _robo_control() -> Path:
    rc = Path(os.environ.get("ROBO_CONTROL_DIR", REPO.parent / "robo-control"))
    if str(rc) not in sys.path:
        sys.path.append(str(rc))
    return rc


def test_recorded_session_exports_to_the_collectors_frec(make_rig, tmp_path, monkeypatch):
    """The same datagrams through the standalone collector's writer and through bipedd -> bus -> the lab's logger
    (robo-control's Recorder) -> bus.mcap -> tools/flight_export.py give the same files, byte for byte: the .frec
    files (two boots: two files) and their summary.json. The collector here is fed each datagram with the receive time
    bipedd stamped, which is the time a collector beside it would have read; the metadata's host is the receiving
    host's (bipedd's Info.hostname), its port bipedd's flight port."""
    rc = _robo_control()
    from robo import bus as robo_bus
    from robo.logger.recorder import Recorder
    sys.path.insert(0, str(TOOLS))
    import flight_collector as C
    import flight_reader as R

    port = free_port()
    rig = make_rig(args=["--flight-port", str(port)])
    d, bus = rig.d, rig.bus
    wait_beacons(rig)                    # State BENCH: activity, the logger records
    monkeypatch.setenv("ROBO_NS", d.ns)
    monkeypatch.setenv("ROBO_ZENOH_SCOUTING", "0")
    logbus = robo_bus.Bus(connect=[d.endpoint], scouting=False, listen=[f"tcp/127.0.0.1:{free_port()}"])
    sessions = tmp_path / "sessions"
    rec = Recorder(logbus, sessions, idle_s=60.0, preroll_s=5.0)
    rec.start()
    try:
        wait_for(lambda: rec._sess is not None, 15, "the logger's session")     # noqa: SLF001
        # An Info in the session (every 2 s): the export takes the receiving host and the port from it.
        wait_for(lambda: "biped" in rec._info, 15, "an Info in the session")    # noqa: SLF001
        t0 = time.monotonic()
        sent = send_records(tmp_path, port, "boot1", ticks=40, boot_id=0xA1)
        raw_send(port, b"not a record")                                         # undecodable: written all the same
        sent += [b"not a record"]
        sent += send_records(tmp_path, port, "boot2", ticks=25, boot_id=0xB2)   # a reboot: a second file
        got = wait_flight(bus, len(sent), since=t0)
        assert [m.data for m in got] == sent
        time.sleep(1.0)                  # the logger has them all
    finally:
        rec.stop()
        logbus.close()
    (sess,) = [p for p in sessions.iterdir() if p.is_dir()]
    host = bus.wait("info").hostname

    ref = tmp_path / "collector"
    col = C.Collector(str(ref), port=port, host=host, log=lambda m: None)
    for m in got:
        col.handle(m.data, m.header.source_time_ns // 1000)
    col.rotate("collector stopped")

    out = tmp_path / "export"
    r = subprocess.run([sys.executable, str(TOOLS / "flight_export.py"), str(sess), "--out", str(out)],
                       capture_output=True, text=True, timeout=60, env=dict(os.environ, ROBO_CONTROL_DIR=str(rc)))
    assert r.returncode == 0, r.stdout + r.stderr
    names = sorted(p.name for p in ref.iterdir())
    assert len(names) == 4 and sorted(p.name for p in out.iterdir()) == names
    for n in names:
        assert filecmp.cmp(ref / n, out / n, shallow=False), n
    frecs = [n for n in names if n.endswith(".frec")]
    loaded = [R.load(str(out / n)) for n in frecs]
    assert sum(len(s.packets) for s in loaded) == len(sent) - 1 and sum(s.undecodable for s in loaded) == 1
    assert loaded[0].meta["host"] == host and loaded[0].meta["port"] == port
