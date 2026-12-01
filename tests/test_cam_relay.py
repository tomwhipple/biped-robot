"""tools/cam_relay.py with synthetic (lavfi) sources only. The v4l2 and rtsp
command lines are checked as STRINGS and never executed: a test must not open
a camera."""
import json
import os
import re
import shutil
import signal
import socket
import sys
import threading
import time
import urllib.request

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import cam_relay as cr  # noqa: E402

needs_ffmpeg = pytest.mark.skipif(shutil.which("ffmpeg") is None,
                                  reason="ffmpeg not installed")


def test_v4l2_asks_for_mjpeg_and_never_raw():
    for p in cr.PRESETS:
        s = cr.Spec(p)
        cmd = " ".join(s.ffmpeg_cmd())
        if s.kind == "v4l2":
            assert "-input_format mjpeg" in cmd
            assert "-c:v copy" in cmd
            assert f"-framerate {s.fps}" in cmd
            assert not re.search(r"yuyv|rawvideo|pix_fmt", cmd, re.I)
    c = cr.Spec("emeet=v4l2:/dev/video0,size=1280x720,fps=10").ffmpeg_cmd()
    assert c[c.index("-i") + 1] == "/dev/video0"
    assert "1280x720" in c


def test_sony_is_rtsp_local_tcp():
    s = cr.Spec([p for p in cr.PRESETS if p.startswith("sony")][0])
    cmd = s.ffmpeg_cmd()
    assert s.kind == "rtsp" and "127.0.0.1:8554/camera" in cmd[cmd.index("-i") + 1]
    assert "tcp" in cmd and "mjpeg" in cmd


@pytest.mark.parametrize("bad", ["x", "a=", "a/b=lavfi:x", "a=usb:1",
                                 "a=lavfi:x,fps=0", "a=lavfi:x,size=ab",
                                 "a=lavfi:x,bogus=1", "a=lavfi:x,epoch=soon",
                                 "a=v4l2:/dev/video0,epoch=now"])
def test_bad_specs(bad):
    with pytest.raises(ValueError):
        cr.Spec(bad)


def test_v4l2_stamp_output_is_the_kernel_buffer_time():
    """A v4l2 source given a stamp fd reads the kernel's buffer times
    (mono2abs, kept by -copyts) and copies the SAME packets, through the same
    bsf, to the JPEG pipe and to framecrc on that fd; still never raw."""
    s = cr.Spec("emeet=v4l2:/dev/video0,size=1280x720,fps=10")
    assert s.stamped
    c = s.ffmpeg_cmd(stamp_fd=7)
    i = c.index("-i")
    assert c[c.index("-ts") + 1] == "mono2abs" and c.index("-ts") < i
    assert "-copyts" in c[i:]
    assert c[-5:] == ["-flush_packets", "1", "-f", "framecrc", "pipe:7"]
    assert c.count("mjpeg2jpeg") == 2 and c.count("copy") == 2
    assert c.count("-map") == 2 and "-" in c
    assert not re.search(r"yuyv|rawvideo|pix_fmt", " ".join(c), re.I)
    # without a stamp fd (and for RTSP, which has no capture time) as before
    assert "mono2abs" not in s.ffmpeg_cmd() and "framecrc" not in s.ffmpeg_cmd()
    sony = cr.Spec([p for p in cr.PRESETS if p.startswith("sony")][0])
    assert not sony.stamped and sony.ffmpeg_cmd(stamp_fd=7) == sony.ffmpeg_cmd()
    assert not cr.Spec("t=lavfi:testsrc").stamped
    assert cr.Spec("t=lavfi:testsrc,epoch=now").stamped


CRC_HEAD = (b"#software: Lavf60.16.100\n#tb 0: 1/1000000\n#media_type 0: video\n"
            b"#codec_id 0: mjpeg\n#dimensions 0: 160x120\n#sar 0: 1/1\n")


def crc(pts_us, size):
    return f"0, {pts_us}, {pts_us},    66667,     {size}, 0xeaba5e43, S=1,        8\n".encode()


def test_stamper_pairs_in_order_and_checks_size():
    st = cr.Stamper(wait_s=0.5, slack=16)
    j1, j2, j3 = b"\xff\xd8" + b"a" * 98, b"\xff\xd8" + b"b" * 198, b"\xff\xd8" + b"c" * 48
    data = CRC_HEAD + crc(1788390475605401, 100) + crc(1788390475672068, 205)
    st.feed(data[:37])                                   # split mid-line
    st.add([j1, j2], now=0.0)
    assert st.frames(0.0) == []                          # j1's line not in yet
    st.feed(data[37:])
    assert st.frames(0.0) == [(j1, 1788390475605401000),
                              (j2, 1788390475672068000)]  # 5 bytes of padding OK
    st.add([j3], now=1.0)
    assert st.frames(1.2) == []                          # waits for its stamp...
    assert st.next_deadline(1.2) == pytest.approx(0.3)
    assert st.frames(1.5) == [(j3, None)]                # ...then goes unstamped
    assert st.unstamped == 1 and st.next_deadline(2.0) is None


def test_stamper_skips_a_lost_frames_stamp_and_a_mismatch():
    st = cr.Stamper(wait_s=0.5, slack=16)
    st.feed(b"#tb 0: 1/1000\n")                         # any time base
    a, b = b"\xff\xd8" + b"a" * 998, b"\xff\xd8" + b"b" * 98
    # the stamp of a 500-byte frame the splitter lost, a's, then one that is
    # far too big for b (not its packet)
    st.feed(crc(1000, 500) + crc(1100, 1000) + crc(1200, 900))
    st.add([a, b], now=0.0)
    assert st.frames(0.0) == [(a, 1100 * 1_000_000), (b, None)]
    assert st.orphans == 1 and st.unstamped == 1
    st2 = cr.Stamper()
    st2.feed(crc(5, 50) + crc(6, 1000))
    st2.add([a], now=0.0)
    assert st2.frames(0.0) == [(a, 6000)] and st2.orphans == 1     # 1/1000000 default


def test_stamper_flushes_when_the_stamp_pipe_ends():
    st = cr.Stamper()
    st.add([b"\xff\xd8x\xff\xd9"], now=0.0)
    st.feed(b"")
    assert st.frames(0.0) == [(b"\xff\xd8x\xff\xd9", None)]


def test_split_jpegs():
    a, b = b"\xff\xd8AAA\xff\xd9", b"\xff\xd8BB\xff\xd9"
    assert cr.split_jpegs(a + b) == ([a, b], b"")
    assert cr.split_jpegs(a + b[:4]) == ([a], b[:4])
    assert cr.split_jpegs(b"junk" + a) == ([a], b"")


def read_parts(sock, n, timeout=8):
    """n Content-Length-framed parts off a raw HTTP response."""
    sock.settimeout(timeout)
    buf, parts = b"", []
    while len(parts) < n:
        d = sock.recv(65536)
        if not d:
            break
        buf += d
        while True:
            m = re.search(rb"Content-Length: (\d+)\r\n\r\n", buf)
            if not m or len(buf) < m.end() + int(m[1]):
                break
            parts.append(buf[m.end():m.end() + int(m[1])])
            buf = buf[m.end() + int(m[1]):]
    return parts


@pytest.fixture
def relay():
    srcs = [cr.Source(cr.Spec("t=lavfi:testsrc,size=160x120,fps=15"), 1.0),
            cr.Source(cr.Spec("u=lavfi:smptebars,size=160x120,fps=15"), 1.0)]
    srv = cr.make_server(srcs, "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    stop = threading.Event()

    def reaper():
        while not stop.wait(0.2):
            for s in srcs:
                s.tick()
    threading.Thread(target=reaper, daemon=True).start()
    yield srv.server_address[1], srcs
    stop.set()
    for s in srcs:
        s.stop()
    srv.shutdown()


def get(port, path):
    s = socket.create_connection(("127.0.0.1", port))
    s.sendall(f"GET {path} HTTP/1.0\r\n\r\n".encode())
    return s


@needs_ffmpeg
def test_streams_jpegs_on_demand_and_idles_out(relay):
    port, (t, u) = relay
    assert not t.proc and not u.proc                     # nothing until watched
    s = get(port, "/t")
    parts = read_parts(s, 4)
    assert len(parts) >= 4
    assert all(p[:2] == b"\xff\xd8" and p[-2:] == b"\xff\xd9" for p in parts)
    assert t.proc is not None and u.proc is None         # only the watched one
    st = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/"))
    assert st["t"]["running"] and st["t"]["clients"] == 1 and not st["u"]["running"]
    s.close()
    deadline = time.time() + 8
    while t.proc is not None and time.time() < deadline:
        time.sleep(0.1)
    assert t.proc is None                                # released after --idle


@needs_ffmpeg
def test_single_frame_and_404(relay):
    port, _ = relay
    jpg = urllib.request.urlopen(f"http://127.0.0.1:{port}/u.jpg", timeout=10).read()
    assert jpg[:2] == b"\xff\xd8"
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(f"http://127.0.0.1:{port}/nope")
    assert e.value.code == 404


@needs_ffmpeg
def test_dead_source_goes_silent_not_frozen(relay):
    """A source that stops producing must send NOTHING -- the console's STALE
    depends on it -- and must be restarted while someone is watching."""
    port, (t, _) = relay
    s = get(port, "/t")
    assert len(read_parts(s, 3)) >= 3
    seq0 = t.seq
    t.proc.send_signal(signal.SIGSTOP)                    # wedged, not dead
    time.sleep(0.6)
    seq1 = t.seq
    time.sleep(1.5)
    assert t.seq == seq1                                  # no frames invented
    t.proc.send_signal(signal.SIGCONT)
    assert len(read_parts(s, 2)) >= 2
    # now kill it outright: the relay restarts it for the viewer still there
    starts = t.starts
    t.proc.kill()
    deadline = time.time() + 8
    while t.starts == starts and time.time() < deadline:
        time.sleep(0.1)
    assert t.starts == starts + 1
    assert len(read_parts(s, 2)) >= 2
    assert seq0 > 0
    s.close()


def test_missing_ffmpeg_is_an_error_not_a_crash():
    src = cr.Source(cr.Spec("t=lavfi:testsrc"), 1.0, ffmpeg="/nonexistent/ffmpeg")
    assert src.attach()
    assert "cannot start ffmpeg" in src.status()["error"]
    src.detach()


@needs_ffmpeg
def test_recording_writes_mp4_and_matching_pts(tmp_path):
    src = cr.Source(cr.Spec("t=lavfi:testsrc,size=160x120,fps=15"), 0.5,
                    record_dir=str(tmp_path))
    srv = cr.make_server([src], "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        s = get(srv.server_address[1], "/t")
        assert len(read_parts(s, 20)) >= 20
        s.close()
        deadline = time.time() + 10
        while src.proc is not None and time.time() < deadline:
            src.tick()
            time.sleep(0.2)
        assert src.proc is None
        time.sleep(1.0)                                  # encoder finishes
        files = sorted(os.listdir(tmp_path))
        assert len(files) == 2 and files[0].endswith("_t.mp4") and files[1].endswith("_t.pts")
        lines = open(tmp_path / files[1]).read().split("\n")
        assert lines[0] == "# timestamp format v2"
        ts = [float(x) for x in lines[1:] if x]
        assert len(ts) >= 20 and ts == sorted(ts)
        assert abs(ts[0] / 1000.0 - time.time()) < 60    # epoch milliseconds
        assert os.path.getsize(tmp_path / files[0]) > 0
        if shutil.which("ffprobe"):
            import subprocess
            n = subprocess.run(
                ["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
                 "-show_entries", "stream=nb_read_frames", "-of", "csv=p=0",
                 str(tmp_path / files[0])], capture_output=True, text=True).stdout.strip()
            assert abs(int(n) - len(ts)) <= 2            # one pts line per frame
    finally:
        src.stop()
        srv.shutdown()


def read_stamped_parts(sock, n, timeout=8):
    """n parts off a raw HTTP response as (jpeg, X-Timestamp-Ns or None)."""
    sock.settimeout(timeout)
    buf, parts = b"", []
    while len(parts) < n:
        d = sock.recv(65536)
        if not d:
            break
        buf += d
        while True:
            m = re.search(rb"--camrelayframe\r\n((?:[^\r\n]+\r\n)*?)\r\n", buf)
            if not m:
                break
            hdr = dict(line.split(b": ", 1) for line in m[1].split(b"\r\n") if line)
            end = m.end() + int(hdr[b"Content-Length"])
            if len(buf) < end:
                break
            ts = hdr.get(b"X-Timestamp-Ns")
            parts.append((buf[m.end():end], None if ts is None else int(ts)))
            buf = buf[end:]
    return parts


EPOCH = "1788390475.605401"          # tools/cam_record.sh's self-test epoch
EPOCH_US = 1788390475605401


@needs_ffmpeg
def test_fake_capture_source_stamps_every_part(relay):
    """The fake capture source through the real ffmpeg pipe: every part of the
    stamped source carries frame k's capture time, EPOCH + k/15 s (to the us),
    before its Content-Length (so read_parts, an old client, still works);
    the unstamped source's parts carry no header."""
    port, _ = relay
    src = cr.Source(cr.Spec(f"f=lavfi:testsrc,size=160x120,fps=15,epoch={EPOCH}"), 1.0)
    srv = cr.make_server([src], "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        s = get(srv.server_address[1], "/f")
        parts = read_stamped_parts(s, 8)
        s.close()
        assert len(parts) >= 8
        for jpeg, ns in parts:
            assert jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
            assert ns is not None and ns % 1000 == 0
            k = round((ns // 1000 - EPOCH_US) * 15 / 1e6)
            assert k >= 0 and abs(ns // 1000 - (EPOCH_US + k * 1e6 / 15)) <= 1
        ks = [round((ns // 1000 - EPOCH_US) * 15 / 1e6) for _, ns in parts]
        assert ks == sorted(set(ks))                     # forward, no repeats
        st = json.load(urllib.request.urlopen(f"http://127.0.0.1:{srv.server_address[1]}/"))
        assert st["f"]["stamped"] and st["f"]["unstamped"] == 0
        r = urllib.request.urlopen(f"http://127.0.0.1:{srv.server_address[1]}/f.jpg", timeout=10)
        assert int(r.headers["X-Timestamp-Ns"]) // 1000 >= EPOCH_US
        s = get(srv.server_address[1], "/f")
        assert len(read_parts(s, 3)) >= 3                # a client that ignores it
        s.close()
    finally:
        src.stop()
        srv.shutdown()
    s = get(port, "/t")
    parts = read_stamped_parts(s, 3)
    s.close()
    assert len(parts) >= 3 and all(ns is None for _, ns in parts)
    st = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/"))
    assert not st["t"]["stamped"]


@needs_ffmpeg
def test_recording_pts_are_capture_times_when_stamped(tmp_path):
    src = cr.Source(cr.Spec(f"f=lavfi:testsrc,size=160x120,fps=15,epoch={EPOCH}"), 0.5,
                    record_dir=str(tmp_path))
    srv = cr.make_server([src], "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        s = get(srv.server_address[1], "/f")
        assert len(read_parts(s, 10)) >= 10
        s.close()
        deadline = time.time() + 10
        while src.proc is not None and time.time() < deadline:
            src.tick()
            time.sleep(0.2)
        assert src.proc is None
        pts = [f for f in os.listdir(tmp_path) if f.endswith(".pts")]
        lines = open(tmp_path / pts[0]).read().split("\n")
        ts = [float(x) for x in lines[1:] if x]
        assert len(ts) >= 10
        # Each is a frame's capture time, in order. The first recorded frame is not always the
        # source's first: on a loaded machine frames pass before the recording starts.
        ks = [round((t - EPOCH_US / 1000) * 15 / 1000) for t in ts]
        assert ks[0] >= 0 and ks == sorted(set(ks))
        for k, t in zip(ks, ts):
            assert t == pytest.approx(EPOCH_US / 1000 + k * 1000 / 15, abs=0.002)
    finally:
        src.stop()
        srv.shutdown()
