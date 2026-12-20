#!/usr/bin/env python3
"""A recorded session's flight records to .frec: what tools/flight_collector.py would have written.

    $ROBO_PY tools/flight_export.py ~/robo-sessions/<session>            # -> <session>/frec/
    $ROBO_PY tools/flight_export.py <session>/bus.mcap --out DIR --label walk2

bipedd puts each flight-record datagram the board sends on the lab's bus raw, as a FlightRecord on
robot/<id>/flight, stamped with the Pi's clock when it arrived (robo-control docs/interfaces.md section 13,
robo-control#134), and the lab's logger records it in the session's bus.mcap. This feeds those datagrams, in the
order they were published, with those receive times, to the collector's own writer (flight_collector.Collector),
so the files are the ones a collector beside bipedd would have written for the same datagrams: the same names,
the same .frec bytes, the same summary.json, split by the same rules (a robot reboot, --split-gap seconds of
silence). tools/flight_reader.py reads them unchanged.

The metadata line's `host` is the host that received the datagrams (the robot's Info.hostname in the session:
the Pi), its `port` the port bipedd took them on (Info.limits flight_port, default 4220); --host and --port say
otherwise. `created_utc` is the first record's receive time, as the collector's is.

Only what the session holds is exported: the logger records the bus while there is activity (with a few seconds of
pre-roll), so a pause in the recording is a gap here, and a gap longer than --split-gap starts a new file.

Runs on robo-control's interpreter (ROBO_PY, as `make bipedd-test` does: it has mcap and protobuf) and reads the
session with robo-control's own reader (robo.logger.reader): ROBO_CONTROL_DIR names the checkout, default the
robo-control beside this repo's main checkout. Stdlib otherwise; data stays where it is.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import flight_collector as C  # noqa: E402
import flightrec as F  # noqa: E402


def robo_control_dir() -> Path:
    env = os.environ.get("ROBO_CONTROL_DIR")
    return Path(env) if env else Path(C.repo_root()).parent / "robo-control"


def _import_reader():
    """robo-control's session reader. Its generated messages (robo_v1_pb2) come from PYTHONPATH when it has them,
    else from the checkout's build/gen/py."""
    rc = robo_control_dir()
    if not (rc / "robo" / "logger" / "reader.py").exists():
        raise SystemExit(f"flight_export: no robo-control checkout at {rc} (set ROBO_CONTROL_DIR)")
    for p in (str(rc), str(rc / "build" / "gen" / "py")):
        if p not in sys.path:
            sys.path.append(p)
    try:
        from robo.logger import reader
    except ImportError as e:
        raise SystemExit(f"flight_export: cannot import robo-control's reader ({e}); run this with robo-control's "
                         "interpreter ($ROBO_CONTROL_DIR/.venv/bin/python), after its `make proto`")
    return reader


def flight_records(session: str | Path, robot: str):
    """(data, receive time in us, sender) of each flight record of `robot` in the session, in the order they were
    recorded, and the robot's latest Info before the first one (or None)."""
    reader = _import_reader()
    out: list[tuple[bytes, int, str]] = []
    info = None
    suffix_flight, suffix_info = f"/robot/{robot}/flight", f"/robot/{robot}/info"
    for r in reader.iter_messages(session):
        if r.key.endswith(suffix_flight) and r.schema.endswith(".FlightRecord"):
            m = r.message
            if isinstance(m, (bytes, bytearray)):
                raise SystemExit("flight_export: robo-control's generated messages (robo_v1_pb2) predate FlightRecord: "
                                 f"run `make proto` in {robo_control_dir()}")
            out.append((bytes(m.data), m.header.source_time_ns // 1000, m.sender))
        elif r.key.endswith(suffix_info) and not isinstance(r.message, (bytes, bytearray)) and (info is None or not out):
            info = r.message
    return out, info


def export(session: str | Path, out_dir: str | Path, robot: str = "biped", label: str | None = None,
           split_gap_s: float = 30.0, split_on_boot: bool = True, port: int | None = None, host: str | None = None,
           log=print) -> list[dict]:
    """Write the session's flight records as .frec files (and their summary.json) into out_dir; the summaries."""
    recs, info = flight_records(session, robot)
    if port is None:
        lim = dict(info.limits) if info is not None else {}
        port = int(lim.get("flight_port") or F.DEFAULT_PORT)
    if host is None:
        host = info.hostname if info is not None and info.hostname else None
    col = C.Collector(str(out_dir), label, split_gap_s, split_on_boot, port, log=log, host=host)
    for data, rx_us, _sender in recs:
        col.handle(data, rx_us)
    col.rotate("end of the recorded session")
    return col.closed


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("session", help="a session directory (its bus.mcap) or an .mcap file")
    p.add_argument("--robot", default="biped", help="the robot's bus id (default biped)")
    p.add_argument("--out", default=None, help="where the files go (default: <session directory>/frec)")
    p.add_argument("--label", default=None, help="appended to the file name, as the collector's --label")
    p.add_argument("--split-gap", type=float, default=30.0,
                   help="seconds of silence that end a file (default 30, the collector's)")
    p.add_argument("--no-split-on-boot", action="store_true", help="keep one file across a robot reboot")
    p.add_argument("--port", type=int, default=None, help="the metadata's port (default: the session's flight_port)")
    p.add_argument("--host", default=None, help="the metadata's host (default: the robot's Info.hostname)")
    a = p.parse_args(argv)
    sess = Path(a.session)
    out = Path(a.out) if a.out else (sess if sess.is_dir() else sess.parent) / "frec"
    closed = export(sess, out, a.robot, a.label, a.split_gap, not a.no_split_on_boot, a.port, a.host,
                    log=lambda m: print(m, flush=True))
    if not closed:
        print(f"no flight records of {a.robot} in {sess}", file=sys.stderr)
        return 1
    print(json.dumps([{k: s[k] for k in ("file", "packets", "start_utc", "end_utc")} for s in closed]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
