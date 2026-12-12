"""tools/venv_check.py on a fake site-packages (#409)."""
import base64
import hashlib
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import venv_check  # noqa: E402


def _h(data: bytes) -> str:
    return "sha256=" + base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode()


def _dist(site, name, files):
    """files: {relpath: bytes}; RECORD describes them as written."""
    info = site / f"{name}-1.0.dist-info"
    info.mkdir()
    (info / "METADATA").write_text(f"Metadata-Version: 2.1\nName: {name}\nVersion: 1.0\n")
    rows = []
    for rel, data in files.items():
        p = site / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
        rows.append(f"{rel},{_h(data)},{len(data)}")
    rows.append(f"{name}-1.0.dist-info/RECORD,,")
    rows.append(f"{name}/__pycache__/x.cpython-312.pyc,,")
    (info / "RECORD").write_text("\n".join(rows) + "\n")


def _run(site, **kw):
    return venv_check.check([site], **kw)


def test_clean(tmp_path):
    _dist(tmp_path, "alpha", {"alpha/a.py": b"print(1)\n"})
    _dist(tmp_path, "beta", {"beta/b.py": b"x = 2\n"})
    r = _run(tmp_path)
    assert venv_check.is_clean(r)
    assert len(r["dists"]) == 2


def test_modified_file(tmp_path):
    _dist(tmp_path, "alpha", {"alpha/a.py": b"print(1)\n"})
    _dist(tmp_path, "beta", {"beta/b.py": b"x = 2\n"})
    (tmp_path / "beta/b.py").write_bytes(b"x = 3\n")  # same size, other content
    r = _run(tmp_path)
    assert not venv_check.is_clean(r)
    bad = {d["name"]: d["bad"] for d in r["dists"] if d["bad"]}
    assert bad == {"beta": [("beta/b.py", "hash")]}
    assert "beta 1.0: 1 of 1 files differ" in venv_check.format_text(r)


def test_missing_file(tmp_path):
    _dist(tmp_path, "alpha", {"alpha/a.py": b"print(1)\n", "alpha/c.py": b"c\n"})
    (tmp_path / "alpha/c.py").unlink()
    r = _run(tmp_path)
    assert [d["bad"] for d in r["dists"]] == [[("alpha/c.py", "missing")]]


def test_overlap(tmp_path):
    shared = "nvidia/cudnn/lib/libcudnn.so.9"
    _dist(tmp_path, "nv-cu12", {shared: b"v12"})
    _dist(tmp_path, "nv-cu13", {shared: b"v13"})  # overwrites the file: cu12 now differs
    r = _run(tmp_path)
    assert r["overlaps"] == {str(tmp_path / shared): ["nv-cu12", "nv-cu13"]}
    assert not venv_check.is_clean(r)
    assert any(d["name"] == "nv-cu12" and d["bad"] for d in r["dists"])
    assert "overlap: nv-cu12 + nv-cu13" in venv_check.format_text(r)


def test_only_filter_and_exit_code(tmp_path, capsys, monkeypatch):
    _dist(tmp_path, "alpha", {"alpha/a.py": b"1\n"})
    _dist(tmp_path, "beta", {"beta/b.py": b"2\n"})
    (tmp_path / "beta/b.py").write_bytes(b"3\n")
    assert [d["name"] for d in _run(tmp_path, only="^alpha$")["dists"]] == ["alpha"]
    assert venv_check.is_clean(_run(tmp_path, only="^alpha$"))
    monkeypatch.setattr(sys, "path", [str(tmp_path)])
    assert venv_check.main(["--only", "^beta$", "--json"]) == 1
    assert '"beta"' in capsys.readouterr().out
