"""link/link_twin.py --flight (robo-control#134): the twin sends flight records as the board's recorder
(firmware/main/flight_rec.h) does -- a ctrl tick record every 50 Hz control tick while armed, an idle one at
10 Hz while benched, a hello every second, link-state events, one boot_id and one seq counter per boot -- in the
firmware's wire format, carrying the twin's own state. Each run sends to a UDP socket of the test's own on
127.0.0.1 (never 4220: a collector may hold it on this machine), and the packets decode with
tools/flight_reader.py's parser from a .frec written as the collector writes one."""
import json
import math
import os
import socket
import subprocess
import sys
import time

from conftest import free_udp_ports

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "link"))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import flight_reader as R  # noqa: E402
import link_twin  # noqa: E402
from flight_reader import F  # noqa: E402

TWIN = os.path.join(ROOT, "link", "link_twin.py")


class Collector:
    """A UDP socket on 127.0.0.1 taking whatever arrives, with its arrival time."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]
        self.got = []                    # (rx_us, bytes)

    def drain(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                data = self.sock.recv(2048)
            except socket.timeout:
                continue
            self.got.append((time.time_ns() // 1000, data))
        return self.got

    def frec(self, path):
        """The datagrams as tools/flight_collector.py writes a session: what flight_reader.load reads."""
        with open(path, "wb") as f:
            f.write(R.FILE_MAGIC + json.dumps({"host": "127.0.0.1", "port": self.port}).encode() + b"\n")
            for rx_us, data in self.got:
                f.write(R.REC.pack(len(data), rx_us) + data)
        return R.load(str(path))

    def close(self):
        self.sock.close()


def start_twin(tmp_path, col, *args, name="twin"):
    port = free_udp_ports(2)
    ready = tmp_path / f"{name}.ready"
    log = tmp_path / f"{name}.flight.hex"
    proc = subprocess.Popen(
        [sys.executable, TWIN, "--port", str(port), "--tlm-port", str(port + 1), "--bind", "127.0.0.1",
         "--ready-file", str(ready), "--quiet", "--flight", f"127.0.0.1:{col.port}", "--flight-log", str(log),
         *args],
        stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    end = time.monotonic() + 15
    while not ready.exists():
        assert time.monotonic() < end and proc.poll() is None, "the twin's ready file"
        time.sleep(0.02)
    return proc, log


def stop(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def sent(log):
    return [bytes.fromhex(line) for line in log.read_text().split()]


def wobble_steps(t_boot_us):
    """The steps the twin's joints are at t_boot_us after it started (its first boot): _joint_wobble."""
    return [2048 + round(a * F.STEPS_PER_REV / (2 * math.pi)) for a in link_twin._joint_wobble(t_boot_us / 1e6)]


def test_armed_twin_sends_a_tick_record_every_control_tick(tmp_path):
    col = Collector()
    proc, log = start_twin(tmp_path, col, "--boot-armed")
    try:
        col.drain(3.0)
    finally:
        stop(proc)
        col.drain(0.2)
        col.close()
    # Byte for byte what the twin says it sent, in order (loopback loses nothing).
    assert [d for _, d in col.got] == sent(log)
    s = col.frec(tmp_path / "twin.frec")
    assert s.undecodable == 0 and len(s.packets) == len(col.got)
    assert len({p["boot_id"] for p in s.packets}) == 1 and s.packets[0]["boot_id"] != 0
    assert sorted(p["seq"] for p in s.packets) == list(range(len(s.packets)))
    assert all(p["drop_net"] == 0 for p in s.packets)

    ticks = sorted(s.ticks, key=lambda p: p["seq"])
    assert all(p["source"] == F.SRC_CTRL for p in ticks)
    # One per control tick: the twin's tick counter, every value once, at 50 Hz on the twin's clock.
    assert [p["tick"] for p in ticks] == list(range(ticks[0]["tick"], ticks[0]["tick"] + len(ticks)))
    span_s = (ticks[-1]["t_boot_us"] - ticks[0]["t_boot_us"]) / 1e6
    assert span_s > 2.0
    rate = (len(ticks) - 1) / span_s
    assert 35.0 <= rate <= 52.0, rate
    # Hellos at 1 Hz: the twin's calibration and counters.
    hellos = sorted(s.hellos, key=lambda p: p["seq"])
    assert len(hellos) in (3, 4), len(hellos)
    gaps = [(b["t_boot_us"] - a["t_boot_us"]) / 1e6 for a, b in zip(hellos, hellos[1:])]
    assert all(0.95 <= g <= 1.2 for g in gaps), gaps
    h = hellos[-1]
    assert h["fw"] == link_twin.FLIGHT_FW and h["utc_synced"] == 1 and h["enabled"] == 1 and h["cal_ok"] == 1
    assert h["id"] == list(link_twin.BUS_SERVO_ID) and h["zero"] == [2048] * 17 and h["fitted"] == [1] * 17
    assert h["produced"] == h["seq"] and h["sent"] == h["seq"]
    # The twin's state: armed with no commander, it stands (STAND, torque on) on the default command.
    stand = list(link_twin.LinkState).index(link_twin.LinkState.STAND)
    for p in ticks:
        assert p["link_state"] == stand
        assert p["flags"] & F.TF_TORQUE and p["flags"] & F.TF_WROTE and not p["flags"] & F.TF_IMU_VALID
        assert p["ctrl"]["vbat_mv"] == 11400 and p["ctrl"]["batt"] == 0
        assert p["ctrl"]["cmd"] == (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        assert p["njoint"] == 17 and [j["bus"] for j in p["joints"]] == list(range(17))
        # The joints are where the twin's wobble has them at that tick (the angles its pose beacon sends).
        want = wobble_steps(p["t_boot_us"])
        assert all(abs(j["pos"] - w) <= 1 for j, w in zip(p["joints"], want)), (p["joints"], want)
        assert all(j["goal"] == j["pos"] and j["flags"] & F.JF_WRITTEN for j in p["joints"])
    # The wobble moves: a recorder that sent one frozen pose would not pass.
    assert len({p["joints"][0]["pos"] for p in ticks}) > 20
    # A link-state event as the loop reports its first state.
    (ev,) = [p for p in s.events if p["code"] == F.EV_LINK_STATE]
    assert (ev["a"], ev["b"], ev["src"]) == (-1, stand, 1)
    # rad back through the hello's calibration: flight_reader's rows give the wobble's angles.
    rows = R.tick_rows(s)
    assert len(rows) == len(ticks)


def test_benched_idle_rate_run_restart_and_out_of_reach(tmp_path):
    """Benched: an idle record at 10 Hz. `run` arms it: ctrl records. Out of reach (`silence`): nothing goes out
    and drop_net counts it. `restart`: a new boot_id, seq from 0."""
    col = Collector()
    proc, log = start_twin(tmp_path, col, "--control")

    def control(line):
        proc.stdin.write((line + "\n").encode())
        proc.stdin.flush()

    try:
        col.drain(2.0)
        n_bench = len(col.got)
        control("run")
        col.drain(1.0)
        control("silence 0.5")
        col.drain(1.0)
        control("restart")
        col.drain(1.0)
    finally:
        stop(proc)
        col.drain(0.2)
        col.close()
    assert [d for _, d in col.got] == sent(log)
    pk = [F.decode(d) for _, d in col.got]
    boots = list(dict.fromkeys(p["boot_id"] for p in pk))
    assert len(boots) == 2
    first = [p for p in pk if p["boot_id"] == boots[0]]
    second = [p for p in pk if p["boot_id"] == boots[1]]

    bench = [p for p in pk[:n_bench] if p["type"] == F.T_TICK]
    assert all(p["source"] == F.SRC_BENCH_IDLE and p["link_state"] == list(link_twin.LinkState).index(
        link_twin.LinkState.BENCH) and not p["flags"] & F.TF_TORQUE for p in bench)
    span_s = (bench[-1]["t_boot_us"] - bench[0]["t_boot_us"]) / 1e6
    assert 8.0 <= (len(bench) - 1) / span_s <= 11.0
    assert [p["tick"] for p in bench] == list(range(1, len(bench) + 1))

    ctrl = [p for p in first if p["type"] == F.T_TICK and p["source"] == F.SRC_CTRL]
    assert len(ctrl) > 40
    # Out of reach for 0.5 s: a gap in seq the size of drop_net, which the next packet carries.
    seqs = [p["seq"] for p in first]
    assert seqs == sorted(seqs)
    lost = sum(b - a - 1 for a, b in zip(seqs, seqs[1:]))
    assert 15 <= lost <= 35, lost
    assert first[-1]["drop_net"] == lost
    # After the restart: seq from 0, benched again (idle records), nothing dropped yet.
    assert second[0]["seq"] == 0 and second[0]["type"] == F.T_HELLO and second[0]["drop_net"] == 0
    assert all(p["source"] == F.SRC_BENCH_IDLE for p in second if p["type"] == F.T_TICK)


def test_rec_on_the_pty_cli(tmp_path):
    """--pty, no --flight: nothing is sent until `rec <ip>:<port>` on the stand-in CLI, which answers as the
    firmware does; each CLI line and reply is a cmd/out event; `rec off` stops it."""
    col = Collector()
    ready = tmp_path / "ready"
    uart = tmp_path / "uart"
    proc = subprocess.Popen([sys.executable, TWIN, "--pty", str(uart), "--ready-file", str(ready), "--quiet"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    fd = None
    try:
        end = time.monotonic() + 15
        while not ready.exists():
            assert time.monotonic() < end and proc.poll() is None
            time.sleep(0.02)
        fd = os.open(str(uart), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)

        def say(line, wait=0.5):
            os.write(fd, line.encode() + b"\r\n")
            out, end = b"", time.monotonic() + wait
            while time.monotonic() < end:
                try:
                    out += os.read(fd, 4096)
                except BlockingIOError:
                    time.sleep(0.02)
            return out.decode(errors="replace")

        say("")
        col.drain(0.5)
        assert col.got == []
        assert "rec off -> 0.0.0.0:4220" in say("rec")
        assert f"rec: on -> 127.0.0.1:{col.port}" in say(f"rec 127.0.0.1:{col.port}")
        col.drain(1.0)
        assert "rec: off" in say("rec off")
        col.drain(0.3)
        n = len(col.got)
        col.drain(0.5)
        assert len(col.got) == n
    finally:
        if fd is not None:
            os.close(fd)
        stop(proc)
        col.close()
    pk = [F.decode(d) for _, d in col.got]
    ev = [(p["code"], p["text"]) for p in pk if p["type"] == F.T_EVENT]
    assert ev[0] == (F.EV_REC, f"rec -> 127.0.0.1:{col.port}")
    assert (F.EV_OUT, f"rec: on -> 127.0.0.1:{col.port}") in ev
    assert ev[-1] == (F.EV_REC, "rec off")
    assert any(p["type"] == F.T_HELLO for p in pk) and any(p["type"] == F.T_TICK for p in pk)


class _NoNet:
    """A socket that sends nowhere: the addresses below are only parsed."""

    def __init__(self):
        self.to = []

    def sendto(self, data, dest):
        self.to.append(dest)

    def close(self):
        pass


def test_rec_command_parses_as_the_firmware():
    r = link_twin.FlightRecorder()
    r.sock.close()
    r.sock = _NoNet()
    try:
        assert r.cli("tether") is None and not r.enabled
        assert r.cli("rec on").startswith("rec: no collector address yet")
        assert r.cli("rec 300.1.1.1").startswith("usage: rec")
        assert r.cli("rec 10.0.0.5") == "rec: on -> 10.0.0.5:4220" and r.dest == ("10.0.0.5", 4220)
        assert r.cli("rec 10.0.0.5:5000") == "rec: on -> 10.0.0.5:5000" and r.enabled
        assert r.cli("rec idle 5") == "rec: idle sample 5 Hz while benched and not streaming"
        assert r.cli("rec off") == "rec: off" and not r.enabled
        assert r.cli("rec status").startswith("rec off -> 10.0.0.5:5000")
        assert r.cli("rec on") == "rec: on" and r.enabled
        # The REC events went where each `rec` pointed it, `rec off`'s before it went off.
        assert r.sock.to == [("10.0.0.5", 4220), ("10.0.0.5", 5000), ("10.0.0.5", 5000), ("10.0.0.5", 5000)]
    finally:
        r.close()
