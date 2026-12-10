"""Runs the real bipedd against link/link_twin.py on loopback, on a Zenoh namespace of its own.

BIPEDD_BIN points at the binary (default build/bipedd/bipedd); robo_v1_pb2 must be importable
(mk/bipedd.mk generates it and sets PYTHONPATH). Run by `make bipedd-test` on robo-control's
interpreter. Every bipedd gets a fresh ROBO_NS, scouting off and a loopback listen endpoint, and
its board is a twin bound to 127.0.0.1 on ports reserved here: nothing reaches the lab's bus or a
robot.
"""
from __future__ import annotations

import json
import os
import random
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import IO

import pytest
import zenoh

import robo_v1_pb2 as pb

REPO = Path(__file__).resolve().parents[3]
BIPEDD_BIN = Path(os.environ.get("BIPEDD_BIN", REPO / "build/bipedd/bipedd"))
TWIN = REPO / "link" / "link_twin.py"
# The board's Wi-Fi CLI: firmware/host/wcli_twin.cpp (the firmware's own session logic, a fake CLI), built
# beside bipedd (mk/bipedd.mk).
WCLI_TWIN = BIPEDD_BIN.parent / "wcli_twin"

# The link's flag bits (link/protocol.py, linkproto/protocol.h).
ENABLE, ESTOP, ARM, POSE, HOME, ATT, STOP, PWR = (1 << b for b in range(8))
REQUEST = POSE | ATT | PWR

TYPES = {
    "info": pb.Info,
    "state": pb.State,
    "event": pb.Event,
    "control/state": pb.ControlState,
    "control/request": pb.ControlRequest,
    "cmd/intent": pb.Intent,
    "cmd/stop": pb.Stop,
    "cmd/home": pb.Home,
    "cli/in": pb.CliLine,
    "cli/out": pb.CliOutput,
    "flight": pb.FlightRecord,
}


PORT_LO, PORT_HI = 12000, 20000


def _worker_slice() -> tuple[int, int]:
    """Each pytest-xdist worker draws from its own slice of 12000-20000, so two workers cannot pick
    the same port between the probe and the bind. The range is below the kernel's ephemeral range
    and below tests/conftest.py's 20000-32000: the pre-push hook runs this suite beside the repo's
    own, whose twins bind with SO_REUSEADDR (a shared port would split a stream, not fail)."""
    w = os.environ.get("PYTEST_XDIST_WORKER", "")
    if w.startswith("gw") and w[2:].isdigit():
        width = (PORT_HI - PORT_LO) // 16
        lo = PORT_LO + (int(w[2:]) % 16) * width
        return lo, lo + width
    return PORT_LO, PORT_HI


def free_port() -> int:
    """A loopback port nobody holds right now, as TCP and as UDP."""
    for _ in range(400):
        port = random.randrange(*_worker_slice())
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as t, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as u:
            try:
                t.bind(("127.0.0.1", port))
                u.bind(("127.0.0.1", port))
            except OSError:
                continue
        return port
    raise RuntimeError("no free loopback port")


def wait_for(pred, timeout: float, what: str, poll: float = 0.02):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        time.sleep(poll)
    raise AssertionError(f"timed out after {timeout} s waiting for {what}")


# ---- the board -----------------------------------------------------------------------------------

class Twin:
    """link/link_twin.py bound to 127.0.0.1, recording every datagram it receives (--record) and
    taking fault commands on stdin (--control). With `pty`, the board's UART0 on a pseudo-terminal
    instead (--pty, issue #395): `uart` is the path bipedd opens, a link to the pty's device. No
    real serial port is ever opened."""

    def __init__(self, tmp: Path, *args: str, name: str = "twin", pty: bool = False,
                 uart: Path | None = None) -> None:
        self.port = free_port()
        self.tlm_port = free_port()
        while self.tlm_port == self.port:
            self.tlm_port = free_port()
        self.uart = (uart or tmp / f"{name}.pty") if pty else None
        self.record = tmp / f"{name}.jsonl"
        self.state_log = tmp / f"{name}.states.jsonl"
        self.log = tmp / f"{name}.log"
        ready = tmp / f"{name}.ready"
        if ready.exists():
            ready.unlink()
        self.args = list(args)
        self._log_fh = open(self.log, "ab")
        link = ["--pty", str(self.uart)] if pty else \
            ["--port", str(self.port), "--tlm-port", str(self.tlm_port), "--bind", "127.0.0.1"]
        self.proc = subprocess.Popen(
            [sys.executable, str(TWIN), *link, "--ready-file", str(ready), "--record", str(self.record),
             "--state-log", str(self.state_log), "--power", "--control", "--quiet", *args],
            stdin=subprocess.PIPE, stdout=self._log_fh, stderr=subprocess.STDOUT, cwd=REPO)
        wait_for(ready.exists, 20, "the twin's ready file")

    @property
    def board(self) -> str:
        """What bipedd reports as its board: the pty's path, or host:port."""
        return str(self.uart) if self.uart else f"127.0.0.1:{self.port}"

    def board_args(self) -> list[str]:
        if self.uart:
            return ["--board-uart", str(self.uart)]
        return ["--board", self.board, "--tlm-port", str(self.tlm_port)]

    def control(self, line: str) -> None:
        assert self.proc.stdin is not None
        self.proc.stdin.write((line + "\n").encode())
        self.proc.stdin.flush()

    def frames(self, since: float = 0.0, until: float = float("inf"), silent: bool = False) -> list[dict]:
        """Every datagram received in [since, until), oldest first; `silent` includes those that
        arrived while the twin played out of reach."""
        if not self.record.exists():
            return []
        out = []
        for line in self.record.read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue           # a line being written
            if "cli" in r:
                continue           # a CLI line (cli_lines)
            if since <= r["t"] < until and (silent or not r.get("silent")):
                out.append(r)
        return out

    def cli_lines(self, since: float = 0.0) -> list[str]:
        """Every CLI line the board's demux took off the wire (--pty) since `since`, oldest first."""
        if not self.record.exists():
            return []
        out = []
        for line in self.record.read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if "cli" in r and r["t"] >= since:
                out.append(r["cli"])
        return out

    def states(self, since: float = 0.0, until: float = float("inf")) -> list[dict]:
        """The twin's changes of link state or torque in [since, until) (--state-log), oldest
        first, each {"t", "state" (LinkState name), "torque"}: what it did while beaconing nobody."""
        if not self.state_log.exists():
            return []
        out = []
        for line in self.state_log.read_text().splitlines():
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if since <= r["t"] < until:
                out.append(r)
        return out

    def state_at(self, t: float) -> dict | None:
        """The twin's state and torque in force at time t."""
        before = self.states(until=t)
        return before[-1] if before else None

    def close(self) -> None:
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self._log_fh.close()


class WcliTwin:
    """The board's Wi-Fi CLI on 127.0.0.1 (wcli_twin: the real wcli::Server, a fake CLI that answers
    `ping <tag>` with `pong <tag> #<n>`). `key_file` is a key file for bipedd (mode 600) holding the
    twin's key, or with `other_key` a different one."""

    def __init__(self, tmp: Path, *args: str, name: str = "wcli", other_key: bool = False) -> None:
        key = os.urandom(32)
        self.key_file = tmp / f"{name}.key"
        self.key_file.write_text((os.urandom(32) if other_key else key).hex() + "\n")
        self.key_file.chmod(0o600)
        self.log = tmp / f"{name}.log"
        self._log_fh = open(self.log, "ab")
        self.proc = subprocess.Popen([str(WCLI_TWIN), "--key-hex", key.hex(), "--port", "0", *args],
                                     stdout=subprocess.PIPE, stderr=self._log_fh)
        assert self.proc.stdout is not None
        line = self.proc.stdout.readline().decode()
        assert line.startswith("listening "), line
        self.port = int(line.split()[1])

    def close(self) -> None:
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        if self.proc.stdout is not None:
            self.proc.stdout.close()
        self._log_fh.close()


# ---- the bus -------------------------------------------------------------------------------------

@dataclass
class Rx:
    mono: float      # time.monotonic() at receipt
    msg: object


class Bus:
    """A controller-side session: records everything under robot/<id>/ and publishes requests."""

    def __init__(self, endpoint: str, ns: str, robot: str = "biped") -> None:
        cfg = zenoh.Config()
        cfg.insert_json5("mode", '"peer"')
        cfg.insert_json5("connect/endpoints", json.dumps([endpoint]))
        cfg.insert_json5("listen/endpoints", "[]")
        cfg.insert_json5("scouting/multicast/enabled", "false")
        cfg.insert_json5("scouting/gossip/enabled", "false")
        self.prefix = f"{ns}/robot/{robot}/"
        self.session = zenoh.open(cfg)
        self.lock = threading.Lock()
        self.rx: dict[str, list[Rx]] = defaultdict(list)
        self._seq: dict[str, int] = defaultdict(int)
        self._sub = self.session.declare_subscriber(self.prefix + "**", self._on_sample)

    def _on_sample(self, sample: zenoh.Sample) -> None:
        topic = str(sample.key_expr)[len(self.prefix):]
        cls = TYPES.get(topic)
        if cls is None:
            return
        msg = cls()
        msg.ParseFromString(sample.payload.to_bytes())
        with self.lock:
            self.rx[topic].append(Rx(time.monotonic(), msg))

    def close(self) -> None:
        self.session.close()

    # ---- receive ----

    def got(self, topic: str, since: float = 0.0) -> list[Rx]:
        with self.lock:
            return [r for r in self.rx[topic] if r.mono >= since]

    def msgs(self, topic: str, since: float = 0.0) -> list:
        return [r.msg for r in self.got(topic, since)]

    def events(self, code: str | None = None, since: float = 0.0) -> list:
        return [e for e in self.msgs("event", since) if code is None or e.code == code]

    def wait(self, topic: str, pred=lambda m: True, since: float = 0.0, timeout: float = 5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for r in self.got(topic, since):
                if pred(r.msg):
                    return r.msg
            time.sleep(0.01)
        raise AssertionError(f"no {topic} matching within {timeout} s; last: {self.msgs(topic, since)[-3:]}")

    def wait_event(self, code: str, since: float = 0.0, timeout: float = 5.0):
        return self.wait("event", lambda e: e.code == code, since, timeout)

    def state(self, since: float = 0.0, pred=lambda s: True, timeout: float = 5.0):
        return self.wait("state", pred, since, timeout)

    # ---- send ----

    def _header(self, topic: str) -> pb.Header:
        self._seq[topic] += 1
        return pb.Header(source_time_ns=time.time_ns(), seq=self._seq[topic])

    def put(self, topic: str, msg) -> None:
        self.session.put(self.prefix + topic, msg.SerializeToString())

    def request(self, cid: str, role: int, action: int, label: str = "") -> None:
        self.put("control/request", pb.ControlRequest(
            header=self._header("control/request"), controller_id=cid, role=role, action=action, label=label))

    def take(self, cid: str, role: int = pb.ROLE_HUMAN, label: str = "") -> None:
        self.request(cid, role, pb.ControlRequest.ACTION_TAKE, label)

    def release(self, cid: str, role: int = pb.ROLE_HUMAN) -> None:
        self.request(cid, role, pb.ControlRequest.ACTION_RELEASE)

    def intent(self, cid: str, **channels: float) -> None:
        self.put("cmd/intent", pb.Intent(header=self._header("cmd/intent"), controller_id=cid, channels=channels))

    def stop(self, sender: str, reason: str = "") -> None:
        self.put("cmd/stop", pb.Stop(header=self._header("cmd/stop"), sender_id=sender, reason=reason))

    def home(self, cid: str) -> None:
        self.put("cmd/home", pb.Home(header=self._header("cmd/home"), controller_id=cid))

    def cli(self, cid: str, text: str, seq: int) -> None:
        self.put("cli/in", pb.CliLine(header=self._header("cli/in"), controller_id=cid, line_seq=seq, text=text))

    def take_and_wait(self, cid: str, role: int = pb.ROLE_HUMAN, label: str = "") -> float:
        t = time.monotonic()
        self.take(cid, role, label)
        self.wait("control/state", lambda m: m.holder_id == cid and not m.stopped, since=t)
        return t


# ---- bipedd --------------------------------------------------------------------------------------

@dataclass
class Daemon:
    proc: subprocess.Popen
    bus: Bus | None
    log: Path
    log_fh: IO[bytes]
    started: float
    ns: str
    checked: bool = field(default=True)   # the teardown asserts rc 0 and no sanitizer report
    endpoint: str = ""                    # bipedd's bus endpoint, tcp/127.0.0.1:<port>

    def log_text(self) -> str:
        return self.log.read_text(errors="replace")

    def stats(self) -> dict[str, int]:
        """The last statistics line's counts ("frames intent N stand N ...")."""
        lines = [ln for ln in self.log_text().splitlines() if "bipedd: frames " in ln]
        assert lines, self.log_text()[-2000:]
        words = lines[-1].replace(",", " ").replace(";", " ").replace(":", " ").split()
        out = {}
        for i in range(len(words) - 1):
            if words[i + 1].isdigit() and not words[i].isdigit():
                out.setdefault(words[i], int(words[i + 1]))
        rel = lines[-1].split("intents relayed ")[1].split(",")[0]
        out["relayed"] = int(rel)
        return out


def start_bipedd(tmp: Path, twin: Twin | None = None, args: list[str] | None = None, conf: str = "",
                 name: str = "bipedd", wait_bus: bool = True, env_set: dict | None = None) -> Daemon:
    """env_set: variables to set over the test's own; a value None removes the variable."""
    ns = "t" + uuid.uuid4().hex[:12]
    port = free_port()
    env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0",
               ROBO_ZENOH_LISTEN=f"tcp/127.0.0.1:{port}")
    env.pop("ROBO_ZENOH_CONNECT", None)
    # A conf file of its own: the test host's /etc/biped.conf must not reach bipedd.
    conf_path = tmp / f"{name}.conf"
    conf_path.write_text(conf)
    env["BIPED_CONF"] = str(conf_path)
    run_dir = tmp / "run"            # the instance locks: shared by the bipedds of one test
    run_dir.mkdir(exist_ok=True)
    env["RUNTIME_DIRECTORY"] = str(run_dir)
    # Under ASan (BIPEDD_SANITIZE=1): what zenoh-c's runtime holds at exit is its own (lsan.supp).
    env["LSAN_OPTIONS"] = f"suppressions={Path(__file__).parent / 'lsan.supp'}:print_suppressions=0"
    for k, v in (env_set or {}).items():
        if v is None:
            env.pop(k, None)
        else:
            env[k] = v
    cmd = [str(BIPEDD_BIN), "--simulated", "--description-commit", "abc123"]
    # The board's flight records on a port of the test's own, never the default 4220 (bipedds run side by side, and
    # a collector may hold 4220 on the machine), unless the test sets one.
    if "flight_port" not in conf and "--flight-port" not in (args or []):
        cmd += ["--flight-port", str(free_port())]
    if twin is not None:
        cmd += twin.board_args()
    log = tmp / f"{name}.log"
    log_fh = open(log, "wb")
    started = time.monotonic()
    proc = subprocess.Popen(cmd + (args or []), env=env, stdout=subprocess.DEVNULL, stderr=log_fh)
    d = Daemon(proc, None, log, log_fh, started, ns, endpoint=f"tcp/127.0.0.1:{port}")
    if not wait_bus:
        return d

    def listening() -> bool:
        if proc.poll() is not None:
            raise AssertionError(f"bipedd exited with {proc.returncode}: {log.read_text()[-2000:]}")
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return True
        except OSError:
            return False

    wait_for(listening, 15, "bipedd's bus endpoint", poll=0.05)
    d.bus = Bus(f"tcp/127.0.0.1:{port}", ns)
    d.bus.wait("control/state", timeout=10)
    # READY goes out once an event subscriber is matched: after it, no event is lost.
    d.bus.wait_event("READY", timeout=15)
    return d


def stop_bipedd(d: Daemon) -> int:
    if d.proc.poll() is None:
        d.proc.send_signal(signal.SIGTERM)
    try:
        rc = d.proc.wait(15)
    except subprocess.TimeoutExpired:
        d.proc.kill()
        rc = d.proc.wait()
    if d.bus is not None:
        d.bus.close()
    d.log_fh.close()
    return rc


@dataclass
class Rig:
    twin: Twin | None
    d: Daemon

    @property
    def bus(self) -> Bus:
        assert self.d.bus is not None
        return self.d.bus


@pytest.fixture
def make_rig(tmp_path):
    twins: list[Twin | WcliTwin] = []
    daemons: list[Daemon] = []

    def twin(*args: str, name: str = "twin", pty: bool = False, uart: Path | None = None) -> Twin:
        t = Twin(tmp_path, *args, name=name, pty=pty, uart=uart)
        twins.append(t)
        return t

    def daemon(t: Twin | None, **kw) -> Daemon:
        d = start_bipedd(tmp_path, t, **kw)
        daemons.append(d)
        return d

    def make(*twin_args: str, board: bool = True, args: list[str] | None = None, conf: str = "",
             env_set: dict | None = None, pty: bool = False, wcli: WcliTwin | None = None) -> Rig:
        t = twin(*twin_args, pty=pty) if board else None
        if wcli is not None:
            conf += f"wcli_key_file = {wcli.key_file}\n"
            args = [*(args or []), "--wcli-port", str(wcli.port)]
        return Rig(t, daemon(t, args=args, conf=conf, env_set=env_set))

    def wcli_twin(*args: str, other_key: bool = False) -> WcliTwin:
        w = WcliTwin(tmp_path, *args, other_key=other_key)
        twins.append(w)
        return w

    make.twin = twin
    make.daemon = daemon
    make.wcli = wcli_twin
    yield make
    failures = []
    for d in daemons:
        rc = stop_bipedd(d)
        text = d.log_text()
        if "AddressSanitizer" in text or "runtime error:" in text or "LeakSanitizer" in text:
            failures.append(f"sanitizer report:\n{text[-4000:]}")
        if d.checked and rc != 0:
            failures.append(f"bipedd exited {rc}\n{text[-4000:]}")
    for t in twins:
        t.close()
    assert not failures, "\n".join(failures)
