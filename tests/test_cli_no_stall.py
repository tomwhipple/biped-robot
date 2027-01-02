"""#297 (2026-11-25): no per-step CLI poll may stall the bench loop. The track player, `pose` streams and `balance`
run in cli::poseTick. Until 2026-11-29 that ran on the housekeeping task, the same task that executes every CLI line;
now it has its own task (firmware/main/bench_loop.h), but every CLI line, tether or Wi-Fi, runs with the bench lock
the loop needs each iteration. A command that blocks still blocks the walking loop for as long as it runs: the old
plain `imu` read the IMU 51 times to time the read, ~115 ms at every step (docs/design-v6/
2026-11-25-weight-shift-snap-sim.md). cli.cpp only builds under ESP-IDF, so these are source-level guards, plus the
host parsers against the reply the firmware now prints."""
import os
import re
import sys

import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MAIN = os.path.join(ROOT, "firmware", "main")
CLI = open(os.path.join(MAIN, "cli.cpp")).read()
WCLI = open(os.path.join(MAIN, "wifi_cli.cpp")).read()
HOUSE = open(os.path.join(MAIN, "link_task.cpp")).read()


def _body(src, signature):
    """The text of the function whose definition starts with `signature`, to its closing brace at column 0."""
    i = src.index(signature)
    j = src.index("\n}\n", i)
    return src[i:j]


IMU = _body(CLI, "void cmdImu(Sink out, int argc, char** argv) {")
STATUS = IMU[IMU.index("// Default: status."):]
STATUS_CODE = re.sub(r"//[^\n]*", "", STATUS)          # the comments may tell the history


def test_the_premise_a_cli_line_holds_the_bench_loops_lock():
    """Since 2026-11-29 the loop has its own task (tests/test_posetick_task.py), but every CLI line still runs with
    the bench lock the loop needs each iteration, so a line that BLOCKS still stalls the walk: the gate stays."""
    house = _body(HOUSE, "void houseTask(void*) {")
    assert "wcliExecute(line.text, line.seq)" in house and "bench::runLine(line.text, &tetherSay" in house
    assert "bench::runLine(line, &wifiSay, /*remote=*/true, &wifiSayNoWait)" in WCLI
    pose = _body(CLI, "void poseTick(Sink out) {")
    assert "trackTick(now, el, out)" in pose and "balTick(now, out)" in pose


def test_plain_imu_reads_nothing_from_the_part_but_its_id():
    assert "peekImu(" in STATUS_CODE                 # the sampler's latest sample
    for slow in ("dev->read(", "readRaw(", "calibrateBias(", "kN", "vTaskDelay("):
        assert slow not in STATUS_CODE, f"plain `imu` does {slow} again: it runs on the bench loop's task (#297)"


def test_imu_diagnostics_that_block_are_refused_while_the_bench_loop_plays():
    gate = IMU.index("benchLoopBusy(out, argv[1])")
    cond = IMU[IMU.index("const bool raw_many"):gate]
    for sub in ("time", "raw", "ae", "bias"):
        assert f'!strcmp(argv[1], "{sub}")' in cond, sub
    assert "atoi(argv[2]) > 1" in cond                   # `imu raw 1` (one read, board_bridge polls it) stays allowed
    for sub in ("time", "raw", "ae"):
        handler = IMU.index(f'if (argc >= 2 && !strcmp(argv[1], "{sub}"))')
        assert gate < handler, f"`imu {sub}` runs before the bench-loop gate"
    assert gate < IMU.index('if (argc >= 2 && !strcmp(argv[1], "bias")) {')
    timing = IMU[IMU.index('if (argc >= 2 && !strcmp(argv[1], "time"))'):]
    assert "dev->read(tmp)" in timing[:timing.index("return;")]          # the timing loop lives in `imu time` only
    busy = _body(CLI, "static bool benchLoopBusy(Sink out, const char* what) {")
    assert "s_traj_active" in busy and "s_track_on" in busy and "s_trace_on" in busy


def test_track_steps_formats_first_and_prints_once():
    trk = _body(CLI, "void cmdTrack(Sink out, int argc, char** argv) {")
    steps = trk[trk.index('if (!strcmp(sub, "steps")) {'):]
    steps = steps[:steps.index("        return;\n    }")]
    assert "say(" not in steps and steps.count("out(") == 1


def test_wifi_cli_sends_outside_its_lock():
    task = _body(WCLI, "void wcliTask(void*) {")
    send = WCLI[WCLI.index("    void send(const wcli::Peer& to"):WCLI.index("    bool submit(")]
    assert "lwip_sendto" not in send                       # send() only queues under g_mu
    assert task.index("unlock();", task.index("g_srv.pump(g_tx, 8);")) < task.index("g_tx.flushOut();")


def test_the_tether_text_never_waits_inside_the_uart_driver():
    """The link task beacons UART0's commander (#395) and waits for the driver's TX lock, which one write holds to its
    end, spinning while the buffer is full. `track steps` hands 1.6 KB over at once: written whole, it kept that task
    from its frames and stops ~100 ms. Line by line was not enough under the bench lock (`help`: ~0.3 s), so the text
    is paced (components/benchloop paced_tx.h, host-tested in test_benchloop.cpp)."""
    code = re.sub(r"//[^\n]*", "", HOUSE)
    assert "void uartSay(const char* s) { g_paced_tx.say(s); }" in code
    assert "uart_get_tx_buffer_free_size(board::kHostUart, &n)" in code
    # kTxPiece / kTxRoom are worked out for this buffer
    app = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "firmware", "main", "app_main.cpp")).read()
    assert "uart_driver_install(board::kHostUart, 512, 512, 0, nullptr, 0)" in app
    # every other write: PacedTx's own, the two beacons, the leg odometry's pose behind the tether's (LEG_ODOM=1 images),
    # and the link task's "line too long". The link task must not sleep in uartSay, and PacedTx is one task's.
    assert code.count("uart_write_bytes(") == 5
    # the pose is a third write, which kTxRoom does not cover: it goes out only with the room test_benchloop.cpp checks
    assert re.search(r"if \(odom::tether\(\) && HostUartPort::room\(\) >= benchloop::kTxRoomFrame2\) \{\s*"
                     r"uint8_t pose\[linkproto::kLegPoseLen\];\s*uart_write_bytes\(", code)
    link = code[code.index("void linkTask(void*) {"):code.index("void houseTask(void*) {")]
    assert "uartSay(" not in link


# ---- the host parsers against the new reply (same line formats as before)

STATUS_REPLY = (
    "driver   QMI8658C\r\n"
    "who_am_i 0x05 (expect 0x05)   rev 0x7C   addr 0x6B\r\n"
    "up        0.0123 -0.0456  0.9988   (body z, yaw stripped = sim framezaxis at yaw 0)\r\n"
    "gyro      0.0010 -0.0020  0.0030 rad/s\r\n"
    "bias      0.00100  0.00200 -0.00300 rad/s   (from NVS)\r\n"
    "mount     0.7071  0.0000  0.7071  0.0000\r\n"
    "levelled yes   accel-reject streak 0\r\n"
    "quat      0.9990  0.0100  0.0200  0.0349\r\n"
    "projgrav -0.0123  0.0456  0.9988   (world +z in BODY frame)\r\n"
    "sample   2 ms old (the sampler's, 4 ms period); `imu time` times the read\r\n")


def test_the_reply_still_has_every_line_the_host_tools_parse():
    for fmt in ('"up       % .4f % .4f % .4f   (body z', '"gyro     % .4f % .4f % .4f rad/s', '"quat     % .4f',
                '"projgrav % .4f % .4f % .4f', '"levelled %s   accel-reject streak %d'):
        assert fmt in STATUS, fmt
    sys.path.insert(0, os.path.join(ROOT, "experiments", "roll-balance"))
    os.environ.setdefault("JAX_PLATFORMS", "cpu")
    H = pytest.importorskip("track_host")
    assert H.yaw_of_imu(STATUS_REPLY) == pytest.approx(4.0, abs=0.1)
    num = r"[-+]?\d*\.?\d+"
    assert re.search(rf"^up\s+({num})\s+({num})\s+({num})", STATUS_REPLY, re.M)        # experiments/stepper/robot_io
    assert re.search(rf"^gyro\s+({num})\s+({num})\s+({num})", STATUS_REPLY, re.M)


# ---- every CLI line, not only `imu` (2026-11-25, second pass): while the bench loop plays, a line that can block the
# housekeeping task for more than ~10 ms is refused before it is dispatched; the rule is wcli::benchLoopRefusal
# (firmware/components/wcli/policy.cpp, host-tested in firmware/host/test_wcli.cpp testBenchLoopGate).

POLICY = open(os.path.join(ROOT, "firmware", "components", "wcli", "policy.cpp")).read()
EXEC = _body(CLI, "void execute(const char* line, Sink out, bool remote) {")


def test_every_line_passes_the_bench_loop_gate_before_it_is_dispatched():
    gate = EXEC.index("if (benchLoopRefuses(out, line, c)) return;")
    first = min(EXEC.index(s) for s in ('#if BIMO_POWER_LITE\n    if (!strcmp(c, "rail"))',
                                        'if (!strcmp(c, "help")'))
    assert gate < first, "a command is dispatched before the bench-loop gate"
    refuses = _body(CLI, "static bool benchLoopRefuses(Sink out, const char* line, const char* cmd) {")
    assert "s_traj_active" in refuses and "s_track_on" in refuses and "s_trace_on" in refuses
    assert "wcli::benchLoopRefusal(line)" in refuses


def test_every_command_word_was_judged_for_the_bench_loop():
    """Default deny covers a new command, but each one dispatched today is named in the rule (the audit)."""
    rule = POLICY[POLICY.index("const char* benchLoopRefusal(const char* line) {"):]
    rule = rule[:rule.index("\n}\n")]
    words = set(re.findall(r'!strcmp\(c, "([^"]+)"\)', EXEC))
    assert {"track", "imu", "cal", "scan", "release", "bench"} <= words
    missing = sorted(w for w in words if f'"{w}"' not in rule)
    assert not missing, f"not judged for the bench loop: {missing}"


def test_the_stop_paths_and_the_walk_polls_are_never_refused():
    rule = POLICY[POLICY.index("const char* benchLoopRefusal(const char* line) {"):]
    head = rule[:rule.index('if (is(c, "help")')]           # everything allowed is decided above the refusals
    for w in ("track", "release", "bench", "fall", "flail", "home"):
        assert f'"{w}"' in head, w
    assert 'is(c, "track")) return nullptr;' in rule      # every `track` form, add/stop/halt/steps included
