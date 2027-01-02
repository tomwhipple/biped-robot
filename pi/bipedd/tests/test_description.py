"""robo/robot.json against what bipedd puts on the bus, and its launch.sim recipe run the way
robo-control's launcher runs it (robo/launch.py: placeholders, the ready file, `bus: listen`)."""
from __future__ import annotations

import ast
import json
import os
import re
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path

import pytest

from conftest import BIPEDD_BIN, REPO, Bus, free_port, wait_for

DESCRIPTION = json.loads((REPO / "robo" / "robot.json").read_text())


def test_robo_control_reads_it():
    rc = os.environ.get("ROBO_CONTROL_DIR")
    if not rc:
        pytest.skip("ROBO_CONTROL_DIR not set (make bipedd-test sets it)")
    sys.path.insert(0, rc)
    try:
        from robo.controller import RobotDescription
    finally:
        sys.path.remove(rc)
    d = RobotDescription.from_dict(DESCRIPTION)
    assert d.id == "biped" and d.kind == "biped"
    assert d.home == {"crouch": 1.0, "arm": 0.0}
    assert [c.name for c in d.position_channels] == ["crouch", "arm"]
    assert len(d.actuators) == 17
    assert d.geometry == DESCRIPTION["geometry"] and len(d.geometry) == 24


def unread_geometry_keys(rc: str | None) -> set[str]:
    """The `geometry` keys that are no field of the console's `Build` in the robo-control checkout `rc` (read
    from its source: no Qt here). Skips only without a robo-control or the biped's schematic in it; a schematic
    without a `Build` fails, as its keys are then read somewhere this test does not look, or nowhere."""
    if not rc:
        pytest.skip("ROBO_CONTROL_DIR not set (make bipedd-test sets it)")
    src = Path(rc) / "robo" / "console" / "schematic" / "biped.py"
    if not src.exists():
        pytest.skip(f"no {src}: no robo-control there, or one from before the biped's schematic")
    build = [n for n in ast.parse(src.read_text()).body if isinstance(n, ast.ClassDef) and n.name == "Build"]
    assert build, f"{src} has no class Build: update that robo-control checkout (its PR 253), or this test"
    return set(DESCRIPTION["geometry"]) - {n.target.id for n in build[0].body if isinstance(n, ast.AnnAssign)}


def test_the_console_reads_every_geometry_key():
    """A key the console does not read would be passed over without a word, and its own default drawn."""
    assert unread_geometry_keys(os.environ.get("ROBO_CONTROL_DIR")) == set()


def test_a_schematic_without_build_fails_and_no_schematic_skips(tmp_path):
    for rc in (None, str(tmp_path / "absent"), str(tmp_path)):
        with pytest.raises(pytest.skip.Exception):
            unread_geometry_keys(rc)
    src = tmp_path / "robo" / "console" / "schematic" / "biped.py"
    src.parent.mkdir(parents=True)
    src.write_text("class BipedSchematic:\n    pass\n")
    with pytest.raises(AssertionError, match="no class Build"):
        unread_geometry_keys(str(tmp_path))
    src.write_text("class Build:\n" + "".join(f"    {k}: float = 0.0\n" for k in list(DESCRIPTION["geometry"])[1:]))
    assert unread_geometry_keys(str(tmp_path)) == {list(DESCRIPTION["geometry"])[0]}


def test_launch_recipe_and_what_the_adapter_says(tmp_path):
    """Starts launch.sim as robo/launch.py would, then holds Info and State to the description."""
    ports: dict[str, int] = {}

    def port(m: re.Match) -> str:
        if m.group(1) not in ports:
            ports[m.group(1)] = free_port()
        return str(ports[m.group(1)])

    subst = {"python": sys.executable, "repo": str(REPO), "run_dir": str(tmp_path),
             "robot_id": DESCRIPTION["id"], "commit": "test"}

    def expand(text: str) -> str:
        if text == "{build}/bipedd/bipedd":
            return str(BIPEDD_BIN)        # this test's build (it may be the ASan one)
        assert "{build}" not in text, text
        text = re.sub(r"\{port:(\w+)\}", port, text)
        for k, v in subst.items():
            text = text.replace("{" + k + "}", v)
        assert "{" not in text, text
        return text

    ns = "t" + uuid.uuid4().hex[:12]
    bus_port = free_port()
    env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0",
               BIPED_CONF=str(tmp_path / "none.conf"), RUNTIME_DIRECTORY=str(tmp_path),
               LSAN_OPTIONS=f"suppressions={Path(__file__).parent / 'lsan.supp'}:print_suppressions=0")
    env.pop("ROBO_ZENOH_CONNECT", None)
    (tmp_path / "none.conf").write_text("")
    procs: list[tuple[str, subprocess.Popen, Path]] = []
    recipe = DESCRIPTION["launch"]["sim"]
    assert [s["name"] for s in recipe] == ["twin", "adapter"]
    assert DESCRIPTION["launch"]["real"] == []
    try:
        for spec in recipe:
            cmd = [expand(c) for c in spec["cmd"]]
            if spec["name"] == "adapter":
                assert spec.get("bus") == "listen"
                penv = dict(env, ROBO_ZENOH_LISTEN=f"tcp/127.0.0.1:{bus_port}")
            else:
                assert "127.0.0.1" in cmd     # the twin binds loopback only
                penv = env
            log = tmp_path / f"{spec['name']}.log"
            fh = open(log, "wb")
            procs.append((spec["name"], subprocess.Popen(cmd, env=penv, cwd=REPO, stdout=fh,
                                                         stderr=subprocess.STDOUT), log))
            fh.close()
            if "ready_file" in spec:
                wait_for(Path(expand(spec["ready_file"])).exists, 20, f"{spec['name']}'s ready file")
        wait_for(lambda: _connectable(bus_port), 15, "the adapter's bus endpoint")
        bus = Bus(f"tcp/127.0.0.1:{bus_port}", ns)
        try:
            info = bus.wait("info", lambda i: i.firmware_version == "link v2", timeout=15)
            assert info.description_commit == "test" and info.simulated and info.kind == DESCRIPTION["kind"]
            for c in DESCRIPTION["intent_channels"]:
                assert float(info.limits[c["name"] + "_min"]) == pytest.approx(c["min"], abs=1e-4), c
                assert float(info.limits[c["name"] + "_max"]) == pytest.approx(c["max"], abs=1e-4), c
            assert float(info.limits["stale_ms"]) == DESCRIPTION["limits"]["stale_ms"]
            assert info.limits["envelope_run"] == DESCRIPTION["limits"]["envelope_run"]
            st = bus.wait("state", lambda s: s.mode == "BENCH", timeout=15)
            assert [a.name for a in st.actuators] == [a["name"] for a in DESCRIPTION["actuators"]]
            assert {s.name for s in st.sensors} == {s["name"] for s in DESCRIPTION["sensors"]}
            assert next(s for s in st.sensors if s.name == "pack").valid   # the twin's --power
        finally:
            bus.close()
    finally:
        for name, p, log in reversed(procs):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
            try:
                rc = p.wait(15)
            except subprocess.TimeoutExpired:
                p.kill()
                rc = p.wait()
            if name == "adapter":
                text = log.read_text(errors="replace")
                assert rc == 0, text[-3000:]
                assert "AddressSanitizer" not in text and "runtime error:" not in text, text[-3000:]


def _connectable(port: int) -> bool:
    import socket
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return True
    except OSError:
        time.sleep(0.05)
        return False
