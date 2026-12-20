#!/usr/bin/env python3
"""Check that an environment's installed files match their wheel RECORDs (#409).

Run with the interpreter whose venv to check:

    .venv/bin/python tools/venv_check.py [--only REGEX] [--json] [--jobs N]

For every installed distribution (importlib.metadata) each RECORD row that carries
a hash is checked: the file must exist, have the recorded size and the recorded
digest (sha256 as urlsafe base64 without padding, per the wheel RECORD format).
Rows with no hash (RECORD itself, .pyc) are skipped. Two distributions that
claim the same file path are reported as an overlap: that is how nvidia-cudnn-cu12
and nvidia-cudnn-cu13 both own nvidia/cudnn/lib/libcudnn.so.9 and corrupt each
other. Read-only: nothing is written into the environment.

Exit status 0 when clean, 1 otherwise.
"""
from __future__ import annotations

import argparse
import base64
import csv
import hashlib
import json
import os
import re
import sys
from concurrent.futures import ThreadPoolExecutor
from importlib import metadata
from pathlib import Path

CHUNK = 1 << 20
SHOW_PATHS = 3


def _digest(path: Path, algo: str) -> str:
    h = hashlib.new(algo)
    with open(path, "rb") as f:
        while chunk := f.read(CHUNK):
            h.update(chunk)
    return base64.urlsafe_b64encode(h.digest()).rstrip(b"=").decode()


def _vkey(v):
    return [(0, int(x)) if x.isdigit() else (1, x) for x in re.split(r"[.+-]", v)]


def _norm(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def _check_file(job):
    root, rel, algo, want, size = job
    p = root / rel
    try:
        st = p.stat()
    except OSError:
        return rel, "missing"
    if size is not None and st.st_size != size:
        return rel, "size"
    try:
        if _digest(p, algo) != want:
            return rel, "hash"
    except OSError:
        return rel, "unreadable"
    return None


def _records(dist):
    """(rel_path, algo, digest, size) for each hashed RECORD row, and all row paths.

    RECORD is parsed here, not through dist.files: newer Pythons drop rows whose
    file is gone, and a missing file is exactly what this tool must report.
    """
    hashed, paths = [], []
    for row in csv.reader((dist.read_text("RECORD") or "").splitlines()):
        if not row or not row[0]:
            continue
        paths.append(row[0])
        h = row[1] if len(row) > 1 else ""
        if not h or "=" not in h:
            continue
        algo, value = h.split("=", 1)
        size = int(row[2]) if len(row) > 2 and row[2].isdigit() else None
        hashed.append((row[0], algo, value, size))
    return hashed, paths


def check(search_paths=None, only=None, jobs=None):
    """Check the distributions found on search_paths (default sys.path).

    Returns a dict: dists (list of {name, version, total, bad: [(path, why)]}) and
    overlaps ({path: [dist names]}).
    """
    pat = re.compile(only) if only else None
    jobs = jobs or min(8, os.cpu_count() or 1)
    kw = {"path": [str(p) for p in search_paths]} if search_paths is not None else {}
    seen, work, owners, dists, groups = set(), [], {}, [], {}
    for dist in metadata.distributions(**kw):
        name = dist.metadata["Name"] or ""
        if not name or (name, dist.version) in seen:
            continue
        seen.add((name, dist.version))
        if pat and not pat.search(_norm(name)):
            continue
        hashed, paths = _records(dist)
        root = Path(str(dist.locate_file("")))
        for p in paths:
            if not p.endswith(".pyc") and not p.endswith("/RECORD"):
                owners.setdefault(os.path.normpath(str(root / p)), []).append(name)
        entry = {"name": name, "version": dist.version, "total": len(hashed), "bad": [],
                 "root": str(root)}
        dists.append(entry)
        groups.setdefault((str(root), _norm(name)), []).append(entry)
        for rel, algo, want, size in hashed:
            work.append((entry, (root, rel, algo, want, size)))

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        for (entry, _), res in zip(work, pool.map(_check_file, (j for _, j in work))):
            if res:
                entry["bad"].append(res)
    overlaps = {p: sorted(set(n)) for p, n in owners.items() if len(set(n)) > 1}
    stale = []
    for (_, norm), es in groups.items():
        if len(es) > 1:
            vers = sorted((e["version"] for e in es), key=_vkey)
            stale.append({"name": norm, "versions": vers})
            for e in es:
                e["stale"] = True
    return {"dists": dists, "overlaps": dict(sorted(overlaps.items())), "stale": stale}


def _rel(path, roots):
    for r in sorted(roots, key=len, reverse=True):
        if path.startswith(r.rstrip("/") + "/"):
            return path[len(r.rstrip("/")) + 1:]
    return path


def format_text(result):
    lines, nbad = [], 0
    roots = {d["root"] for d in result["dists"]}
    for st in result["stale"]:
        v = st["versions"]
        lines.append(f"stale: {st['name']} has dist-info for {', '.join(v[:-1])} and {v[-1]} "
                     "(one is left over from an upgrade; a pip uninstall would delete the other "
                     "version's files)")
    for d in result["dists"]:
        if not d["bad"]:
            continue
        nbad += 1
        shown = ", ".join(f"{p} ({why})" for p, why in d["bad"][:SHOW_PATHS])
        more = len(d["bad"]) - SHOW_PATHS
        tag = " (stale)" if d.get("stale") else ""
        lines.append(f"{d['name']} {d['version']}{tag}: {len(d['bad'])} of {d['total']} files differ: "
                     f"{shown}" + (f", +{more} more" if more > 0 else ""))
    groups = {}
    for p, names in result["overlaps"].items():
        groups.setdefault(tuple(names), []).append(_rel(p, roots))
    for names, paths in groups.items():
        lines.append(f"overlap: {' + '.join(names)} both own {len(paths)} path(s), e.g. "
                     + ", ".join(paths[:SHOW_PATHS]))
    lines.append(f"checked {len(result['dists'])} distributions: {nbad} with differing files, "
                 f"{len(result['overlaps'])} overlapping paths, {len(result['stale'])} stale")
    return "\n".join(lines)


def is_clean(result):
    return (not result["overlaps"] and not result["stale"]
            and not any(d["bad"] for d in result["dists"]))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--only", help="regex on the normalised distribution name")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
    args = ap.parse_args(argv)
    result = check(only=args.only, jobs=args.jobs)
    if args.json:
        print(json.dumps(result, indent=1))
    else:
        print(format_text(result))
    return 0 if is_clean(result) else 1


if __name__ == "__main__":
    sys.exit(main())
