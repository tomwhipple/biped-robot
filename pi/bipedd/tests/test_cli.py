"""The board's command line on the bus (robo-control docs/interfaces.md section 12, robo-control#132): the real
bipedd relays a CLI line from the human holding control to the board's UART0 and publishes every text line the
board prints on cli/out. The board is link/link_twin.py --pty, whose CLI is a stand-in (it knows `tether`); no
real serial port is opened.
"""
from __future__ import annotations

import time

import robo_v1_pb2 as pb
from conftest import ENABLE, wait_for
from test_bipedd import arm, mark, wait_beacons


def _out(bus, pred, since=0.0, timeout=5.0):
    return bus.wait("cli/out", pred, since=since, timeout=timeout)


def _denied(bus, since, text, timeout=5.0):
    return bus.wait("event", lambda e: e.code == "CLI_DENIED" and text in e.text, since=since, timeout=timeout)


def test_cli_line_reaches_the_board_and_its_reply_comes_back(make_rig):
    """A human holder's line goes to the board as one CLI line; bipedd echoes it on cli/out, then the board's
    answer follows there with the line's sender and seq, and stays in the journal."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    info = bus.wait("info", lambda i: i.firmware_version == "link v2")
    assert info.limits["cli"] == "uart" and info.limits["cli_max_line"] == "192"
    t = bus.take_and_wait("alice")
    bus.cli("alice", "tether", 5)
    echo = _out(bus, lambda m: m.input, since=t)
    assert (echo.text, echo.controller_id, echo.line_seq) == ("tether", "alice", 5)
    reply = _out(bus, lambda m: not m.input and m.text.startswith("tether:"), since=t)
    assert reply.text.startswith("tether: commander yes, frames ")   # bipedd registered: it is the commander
    assert (reply.controller_id, reply.line_seq) == ("alice", 5)
    assert reply.header.seq > echo.header.seq
    bus.cli("alice", "stat", 6)
    unknown = _out(bus, lambda m: not m.input and m.line_seq == 6, since=t)
    assert unknown.text == "? (try `help`)"
    assert twin.cli_lines() == ["tether", "stat"]
    assert not bus.events("CLI_DENIED")
    wait_for(lambda: "cli from alice line 5: tether" in rig.d.log_text(), 5, "the relayed line in the journal")
    wait_for(lambda: "board: tether: commander yes" in rig.d.log_text(), 5, "the reply in the journal")


def test_cli_lines_between_frames(make_rig):
    """Lines typed while the robot is armed and driven at 20 Hz in 24 B frames (status reads, the lines an armed
    robot takes): every frame still decodes whole on the board's demux and every line arrives whole, never inside
    a frame."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    t = arm(rig)
    t1 = mark()
    sent = []
    for i in range(40):
        bus.intent("alice", arm=1, vx=0.2, vy=0.1)
        if i % 4 == 0:
            line = f"stat {i} " + "x" * 120
            bus.cli("alice", line, 100 + i)
            sent.append(line)
        time.sleep(0.05)
    wait_for(lambda: len(twin.cli_lines(since=t1)) == len(sent), 5, "every line on the board")
    assert twin.cli_lines(since=t1) == sent
    frames = twin.frames(since=t)
    assert all("error" not in f for f in frames), [f for f in frames if "error" in f]
    assert len([f for f in frames if f["len"] == 24 and f["flags"] & ENABLE]) >= 30
    assert not bus.events("CLI_DENIED")
    assert bus.state(t1, lambda s: s.mode == "LIVE")


def test_cli_refusals(make_rig):
    """Only the human holding control, with no stop latched, within the line rules and the rate: every other line
    is a CLI_DENIED and nothing reaches the board."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t = mark()
    bus.cli("bob", "stat", 1)                                   # nobody holds control
    assert "bob line 1: does not hold control" in _denied(bus, t, "bob line 1").text
    bus.take_and_wait("agent-1", role=pb.ROLE_AGENT, label="agent")
    bus.cli("agent-1", "run", 2)                                # an agent holds it: no
    assert "only a person" in _denied(bus, t, "agent-1 line 2").text
    bus.take_and_wait("alice")                                  # a person takes from the agent
    bus.cli("agent-1", "run", 3)                                # the agent no longer holds it
    assert "does not hold control" in _denied(bus, t, "agent-1 line 3").text
    bus.cli("bob", "stat", 4)                                   # someone else holds it
    _denied(bus, t, "bob line 4")
    bus.cli("alice", "x" * 193, 5)                              # longer than the firmware's 192
    assert "193 characters" in _denied(bus, t, "alice line 5").text
    bus.cli("alice", "stat\x07", 6)                             # a control character
    assert "0x07" in _denied(bus, t, "alice line 6").text
    bus.cli("alice", "stat\nrun", 7)                            # two lines in one
    assert "0x0a" in _denied(bus, t, "alice line 7").text
    bus.cli("alice", "", 8)
    assert "empty" in _denied(bus, t, "alice line 8").text
    bus.cli("alice", "BM\x02xyz", 9)
    _denied(bus, t, "alice line 9")
    bus.cli("alice", "BMxyz", 10)                               # the board would take it for a frame
    assert "command frame" in _denied(bus, t, "alice line 10").text
    t_stop = time.monotonic()
    bus.stop("carol", "test")
    bus.wait("control/state", lambda m: m.stopped, since=t_stop)
    bus.cli("alice", "stat", 11)                                # a stop is latched
    assert "stop is latched" in _denied(bus, t, "alice line 11").text
    time.sleep(0.5)
    assert twin.cli_lines() == []
    assert not [m for m in bus.msgs("cli/out") if m.input]

    # taken again (the latch clears): lines go through, at most 10 a second
    t2 = bus.take_and_wait("alice")
    for i in range(12):
        bus.cli("alice", f"stat {i}", 20 + i)
    wait_for(lambda: len(twin.cli_lines()) == 10, 5, "ten lines on the board")
    _denied(bus, t2, "more than 10 lines in 1000 ms")
    time.sleep(0.3)
    assert twin.cli_lines() == [f"stat {i}" for i in range(10)]
    assert len(bus.events("CLI_DENIED", since=t2)) == 2
    assert len([m for m in bus.msgs("cli/out", since=t2) if m.input]) == 10


def test_cli_mode_rule_over_the_uart(make_rig):
    """A line on the UART is a tether line, so bipedd applies the Wi-Fi CLI's mode rule to it: `run` never goes
    (arming is the arm channel's), and while the robot runs (bipedd's L == 1, or a beacon in any mode but BENCH,
    as after a `run` typed on the USB tether) only the status reads go. Benched, the bench lines go as before."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t = bus.take_and_wait("alice")
    bus.cli("alice", "run", 1)                                  # benched: `run` refused, any form
    assert "arm with the `arm` channel" in _denied(bus, t, "alice line 1").text
    bus.cli("alice", "  run\t3", 2)
    _denied(bus, t, "alice line 2")
    for i, line in enumerate(("tether", "torque off", "bench", "runs"), 3):   # benched: the rest goes
        bus.cli("alice", line, i)
    wait_for(lambda: twin.cli_lines() == ["tether", "torque off", "bench", "runs"], 5, "the bench lines")
    _out(bus, lambda m: not m.input and m.text.startswith("tether:"), since=t)
    assert len(bus.events("CLI_DENIED", since=t)) == 2

    # Running with L == 0: the twin armed by its tethered `run`, bipedd's arm level low.
    t1 = mark()
    twin.control("run")
    s = wait_beacons(rig, lambda s: s.mode not in ("BENCH", "NO_LINK"), since=t1)
    assert "ARMED" not in s.flags
    bus.cli("alice", "torque off", 10)
    ev = _denied(bus, t1, "alice line 10")
    assert "the robot is armed: only status reads" in ev.text and "L=0" in ev.text
    bus.cli("alice", "stat", 11)
    bus.cli("alice", "run", 12)
    _denied(bus, t1, "alice line 12")
    wait_for(lambda: twin.cli_lines(since=t1) == ["stat"], 5, "the status read on the board")

    # Running with L == 1: the arm channel's 0 -> 1 raises bipedd's level (a `run` request to a running robot).
    t2 = mark()
    bus.intent("alice", arm=0)                                  # recorded: never an edge
    bus.intent("alice", arm=1)
    bus.wait_event("ARMED", since=t2)
    wait_beacons(rig, lambda s: "ARMED" in s.flags and s.mode not in ("BENCH", "NO_LINK"), since=t2)
    t3 = mark()
    for i, line in enumerate(("pose stand", "bench", "tether", "cal set 3 0.25"), 20):
        bus.cli("alice", line, i)
        assert "L=1" in _denied(bus, t3, f"alice line {i}").text
    bus.cli("alice", "cal show", 30)
    bus.cli("alice", "help", 31)
    wait_for(lambda: twin.cli_lines(since=t3) == ["cal show", "help"], 5, "the status reads on the board")
    assert len(bus.events("CLI_DENIED", since=t3)) == 4


def test_cli_with_no_board_is_refused(make_rig):
    """No board address: on the bus, but a line is refused (NO_LINK) and nothing is opened or sent."""
    rig = make_rig(board=False)
    bus = rig.bus
    info = bus.wait("info")
    assert info.limits["cli"].startswith("none")
    t = bus.take_and_wait("alice")
    bus.cli("alice", "tether", 1)
    assert "no board address" in _denied(bus, t, "alice line 1").text
    time.sleep(0.3)
    assert not bus.msgs("cli/out")


def test_cli_over_udp_without_a_key_is_refused(make_rig):
    """A board on UDP and no Wi-Fi CLI key in the conf file: a line is refused with the reason, nothing is sent."""
    rig = make_rig()
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    assert "no Wi-Fi CLI key" in bus.wait("info").limits["cli"]
    t = bus.take_and_wait("alice")
    bus.cli("alice", "tether", 1)
    assert "no Wi-Fi CLI key" in _denied(bus, t, "alice line 1").text
    time.sleep(0.3)
    assert not bus.msgs("cli/out")
    assert "CLI lines to the board are refused" in rig.d.log_text()


def test_cli_over_udp_goes_to_the_wifi_cli(make_rig):
    """A board on UDP: a line from the human holder goes to the board's Wi-Fi CLI (the firmware's own session
    logic, wcli_twin), at most once, and its output comes back on cli/out; refusals as over the UART."""
    w = make_rig.wcli()
    rig = make_rig(wcli=w)
    bus = rig.bus
    wait_beacons(rig)
    assert bus.wait("info").limits["cli"] == "wifi"
    t = bus.take_and_wait("alice")
    bus.cli("alice", "ping a", 1)
    echo = _out(bus, lambda m: m.input, since=t)
    assert (echo.text, echo.line_seq) == ("ping a", 1)
    reply = _out(bus, lambda m: not m.input and m.text.startswith("pong"), since=t)
    assert (reply.text, reply.controller_id, reply.line_seq) == ("pong a #1", "alice", 1)
    for i in range(2, 5):
        bus.cli("alice", f"ping b{i}", i)
    for i in range(2, 5):      # queued behind each other; each reply names its own line
        r = _out(bus, lambda m, i=i: m.text == f"pong b{i} #1", since=t)
        assert (r.controller_id, r.line_seq) == ("alice", i)
    bus.cli("alice", "ping a", 5)
    _out(bus, lambda m: m.text == "pong a #2", since=t)      # the second run of `ping a`: each line ran once
    wait_for(lambda: "board (wifi): pong a #1" in rig.d.log_text(), 5, "the board's reply in the journal")
    bus.cli("alice", "wcli key " + "ab" * 32, 6)              # a secret never goes on the air
    ev = _denied(bus, t, "alice line 6")
    assert "a secret (wcli key <redacted>)" in ev.text and "abab" not in ev.text
    bus.cli("bob", "ping x", 7)
    _denied(bus, t, "bob line 7")
    time.sleep(0.5)
    assert not [m for m in bus.msgs("cli/out", since=t) if "pong x" in m.text]
    assert not bus.events("CLI_LOST")


def test_cli_over_udp_refused_by_the_board_or_unpaired(make_rig):
    """The board's Wi-Fi CLI is bench-only: armed, it refuses a line, and that comes back as its words and a
    CLI_DENIED. With a key the board does not have, no session is made and the line is refused, not sent."""
    w = make_rig.wcli("--armed")
    rig = make_rig(wcli=w)
    bus = rig.bus
    wait_beacons(rig)
    t = bus.take_and_wait("alice")
    bus.cli("alice", "ping a", 1)
    assert "refused it over Wi-Fi" in _denied(bus, t, "alice line 1").text
    assert [m for m in bus.msgs("cli/out", since=t) if not m.input]   # the board's own reason
    assert not [m for m in bus.msgs("cli/out", since=t) if m.text.startswith("pong")]

    w2 = make_rig.wcli(other_key=True)
    rig2 = make_rig(wcli=w2)
    bus2 = rig2.bus
    wait_beacons(rig2)
    t2 = bus2.take_and_wait("alice")
    for i in range(4):          # held past the session timeout by the lines themselves (each is a heartbeat)
        bus2.cli("alice", f"ping {i}", 10 + i)
        time.sleep(0.8)
    ev = _denied(bus2, t2, "alice line 10", timeout=8.0)
    assert "no Wi-Fi CLI session" in ev.text
    assert not [m for m in bus2.msgs("cli/out", since=t2) if not m.input]


def test_board_text_is_published_while_nobody_holds_control(make_rig):
    """The board's own lines (a verdict, its boot banner after a restart) are on cli/out for everyone, with no
    holder and no line relayed yet, and still in the journal."""
    rig = make_rig(pty=True)
    twin, bus = rig.twin, rig.bus
    wait_beacons(rig)
    t = mark()
    twin.control("say balance verdict DISARMED_HOME")
    m = _out(bus, lambda o: o.text == "balance verdict DISARMED_HOME", since=t)
    assert not m.input and m.controller_id == "" and m.line_seq == 0
    assert bus.wait("control/state").holder_id == ""
    twin.control("restart")
    _out(bus, lambda o: o.text.startswith("bimo ready"), since=t)
    wait_for(lambda: "board: balance verdict DISARMED_HOME" in rig.d.log_text(), 5, "the line in the journal")
